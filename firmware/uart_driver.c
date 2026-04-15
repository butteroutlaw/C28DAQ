#include "uart_driver.h"
#include "channel_ids.h"

// ── Init ─────────────────────────────────────────────────────────────────────
// Direct register writes — driverlib's SCI_setConfig / SCI_disableFIFO do not
// produce a working configuration on C2000Ware 6.x for this baud/clock combo.
// FIFO is left in its default enabled state; writing to SCIFFTX breaks TX.
void UART_init(void) {
    GPIO_setPinConfig(GPIO_42_SCITXDA);
    GPIO_setDirectionMode(42, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(42, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_43_SCIRXDA);
    GPIO_setDirectionMode(43, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(43, GPIO_PIN_TYPE_STD);

    EALLOW;
    HWREGH(SCIA_BASE + SCI_O_CTL1) &= ~SCI_CTL1_SWRESET;    // hold in reset
    HWREGH(SCIA_BASE + SCI_O_CCR)   = 0x0007;               // 8N1
    HWREGH(SCIA_BASE + SCI_O_HBAUD) = 0x0000;
    HWREGH(SCIA_BASE + SCI_O_LBAUD) = 0x001A;               // BRR=26 → 115200 baud
    HWREGH(SCIA_BASE + SCI_O_CTL1)  = SCI_CTL1_TXENA | SCI_CTL1_RXENA;
    HWREGH(SCIA_BASE + SCI_O_CTL1) |= SCI_CTL1_SWRESET;     // release reset
    EDIS;
}

// ── Internal: XOR checksum over channel + type + 4 payload bytes ────────────
static uint8_t computeChecksum(uint8_t ch, uint8_t type, uint8_t* payload) {
    uint8_t crc = ch ^ type;
    crc ^= (payload[0] & 0xFF);
    crc ^= (payload[1] & 0xFF);
    crc ^= (payload[2] & 0xFF);
    crc ^= (payload[3] & 0xFF);
    return crc;
}

// ── Core TX — assemble and send one 9-byte packet ───────────────────────────
// Polls TXEMPTY between bytes (TXRDY/TXFFST give wrong results in this config).
void UART_sendPacket(uint8_t channel_id, uint8_t data_type, void* data_ptr) {
    UART_Packet_t pkt;
    uint16_t* src = (uint16_t*)data_ptr;

    pkt.header     = UART_HEADER_BYTE;
    pkt.channel_id = channel_id;
    pkt.data_type  = data_type;
    pkt.payload[0] = (uint8_t)(src[0] & 0xFF);
    pkt.payload[1] = (uint8_t)((src[0] >> 8) & 0xFF);
    pkt.payload[2] = (uint8_t)(src[1] & 0xFF);
    pkt.payload[3] = (uint8_t)((src[1] >> 8) & 0xFF);
    pkt.checksum   = computeChecksum(channel_id, data_type, pkt.payload);
    pkt.terminator = UART_TERMINATOR;

    uint8_t fields[9];
    fields[0] = pkt.header;
    fields[1] = pkt.channel_id;
    fields[2] = pkt.data_type;
    fields[3] = pkt.payload[0];
    fields[4] = pkt.payload[1];
    fields[5] = pkt.payload[2];
    fields[6] = pkt.payload[3];
    fields[7] = pkt.checksum;
    fields[8] = pkt.terminator;

    uint8_t i;
    for (i = 0; i < 9; i++) {
        while ((HWREGH(SCIA_BASE + SCI_O_CTL2) & SCI_CTL2_TXEMPTY) == 0);
        HWREGH(SCIA_BASE + SCI_O_TXBUF) = fields[i] & 0xFF;
    }
}

// ── TX convenience wrappers ─────────────────────────────────────────────────
void UART_sendFloat (uint8_t ch, float    v) { UART_sendPacket(ch, 2, (void*)&v); }
void UART_sendUint32(uint8_t ch, uint32_t v) { UART_sendPacket(ch, 3, (void*)&v); }

void UART_sendUint16(uint8_t ch, uint16_t v) {
    uint32_t padded = (uint32_t)v;
    UART_sendPacket(ch, 0, (void*)&padded);
}

void UART_sendInt16(uint8_t ch, int16_t v) {
    int32_t padded = (int32_t)v;
    UART_sendPacket(ch, 1, (void*)&padded);
}

// ── RX ──────────────────────────────────────────────────────────────────────
// SCIRXST.RXRDY goes high when a byte sits in SCIRXBUF. MATLAB sends single
// command bytes (not framed packets) — short control signals don't need framing.
uint8_t UART_readByteNonBlocking(void) {
    if (HWREGH(SCIA_BASE + SCI_O_RXST) & SCI_RXST_RXRDY) {
        return (uint8_t)(HWREGH(SCIA_BASE + SCI_O_RXBUF) & 0xFF);
    }
    return 0xFF;  // sentinel: no byte available
}

uint8_t UART_readByteBlocking(uint32_t timeoutMs) {
    // Each loop iteration is roughly 10 cycles at 100MHz = 100ns,
    // so timeoutMs * 10000 iterations ≈ timeoutMs milliseconds.
    uint32_t maxIter = timeoutMs * 10000UL;
    uint32_t i;
    for (i = 0; i < maxIter; i++) {
        if (HWREGH(SCIA_BASE + SCI_O_RXST) & SCI_RXST_RXRDY) {
            return (uint8_t)(HWREGH(SCIA_BASE + SCI_O_RXBUF) & 0xFF);
        }
    }
    return 0xFF;  // timeout sentinel
}

// ── 2D array transmit with per-array retry ──────────────────────────────────
// Per-array protocol:
//   STATUS_DIM packet  (CH_STATUS_BITS, uint32: high16=arrayIndex, low16=STATUS_DIM)
//   rows               (CH_ARRAY(idx), uint16)
//   cols               (CH_ARRAY(idx), uint16)
//   rows*cols data     (CH_ARRAY(idx), float32 or uint16, row-major)
//
// After transmitting, DSP polls briefly for CMD_RETRY_ARRAY from MATLAB. If
// received, DSP sends STATUS_RETRY_ACK and retransmits from the DIM packet.
// The retry loop bounds at MAX_RETRIES to avoid livelocking on persistent noise.
#define MAX_RETRIES     3
#define RETRY_WAIT_MS   500

static void sendArrayBody(uint8_t ch, uint8_t arrayIndex, uint16_t rows, uint16_t cols,
                          float* fData, uint16_t* uData) {
    UART_sendUint32(CH_STATUS_BITS, ((uint32_t)arrayIndex << 16) | STATUS_DIM);
    UART_sendUint16(ch, rows);
    UART_sendUint16(ch, cols);

    uint16_t r, c;
    if (fData != 0) {
        for (r = 0; r < rows; r++)
            for (c = 0; c < cols; c++)
                UART_sendFloat(ch, fData[r * cols + c]);
    } else {
        for (r = 0; r < rows; r++)
            for (c = 0; c < cols; c++)
                UART_sendUint16(ch, uData[r * cols + c]);
    }
}

static void sendWithRetry(uint8_t arrayIndex, uint16_t rows, uint16_t cols,
                          float* fData, uint16_t* uData) {
    uint8_t ch = CH_ARRAY(arrayIndex);
    uint8_t attempt;

    for (attempt = 0; attempt <= MAX_RETRIES; attempt++) {
        sendArrayBody(ch, arrayIndex, rows, cols, fData, uData);

        uint8_t cmd = UART_readByteBlocking(RETRY_WAIT_MS);
        if (cmd != CMD_RETRY_ARRAY) {
            // No retry requested — MATLAB accepted this array, move on
            return;
        }

        uint8_t requestedIdx = UART_readByteBlocking(200);
        if (requestedIdx != arrayIndex) {
            // Retry was for a different array — leave it for the next loop
            return;
        }

        if (attempt < MAX_RETRIES) {
            UART_sendUint32(CH_STATUS_BITS,
                            ((uint32_t)arrayIndex << 16) | STATUS_RETRY_ACK);
            // fall through and retransmit
        }
        // attempt == MAX_RETRIES: return anyway and let MATLAB report failure
    }
}

void c28daq_send_2d_float(uint8_t arrayIndex, float* data, uint16_t rows, uint16_t cols) {
    sendWithRetry(arrayIndex, rows, cols, data, 0);
}

void c28daq_send_2d_uint16(uint8_t arrayIndex, uint16_t* data, uint16_t rows, uint16_t cols) {
    sendWithRetry(arrayIndex, rows, cols, 0, data);
}
