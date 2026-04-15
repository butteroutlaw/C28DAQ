#ifndef UART_DRIVER_H
#define UART_DRIVER_H

#include "sci.h"
#include "gpio.h"
#include "device.h"
#include <stdint.h>
#include <stdbool.h>

// ── Wire format ──────────────────────────────────────────────────────────────
#define UART_HEADER_BYTE    0xAA
#define UART_TERMINATOR     0x55
#define UART_BAUD_RATE      115200
#define UART_LSPCLK_FREQ    25000000U   // 100MHz SYSCLK / 4 = 25MHz
                                        // BRR = (25MHz/(115200*8))-1 = 26 = 0x1A

// ── Packet structure (9 bytes total) ────────────────────────────────────────
//  Byte 0   : 0xAA header
//  Byte 1   : channel_id
//  Byte 2   : data_type   0=uint16  1=int16  2=float32  3=uint32
//  Byte 3-6 : payload     (LSB first, zero-padded for types < 4 bytes)
//  Byte 7   : checksum    XOR of bytes 1..6
//  Byte 8   : 0x55 terminator
//
// C2000 note: uint8_t occupies a full 16-bit word on this architecture. Raw
// pointer iteration over a struct skips bytes. UART_sendPacket extracts each
// field explicitly to dodge that.
typedef struct {
    uint8_t header;
    uint8_t channel_id;
    uint8_t data_type;
    uint8_t payload[4];
    uint8_t checksum;
    uint8_t terminator;
} UART_Packet_t;

// ── Low-level UART driver (internal use) ────────────────────────────────────
void    UART_init(void);
void    UART_sendPacket(uint8_t channel_id, uint8_t data_type, void* data_ptr);
void    UART_sendFloat(uint8_t channel_id, float    value);
void    UART_sendUint16(uint8_t channel_id, uint16_t value);
void    UART_sendUint32(uint8_t channel_id, uint32_t value);
void    UART_sendInt16(uint8_t channel_id, int16_t  value);
uint8_t UART_readByteNonBlocking(void);
uint8_t UART_readByteBlocking(uint32_t timeoutMs);

// ── C28DAQ public API — call these from inside your on_process callback ────
// Sends one 2D array (row-major, max rows*cols ≤ 65535) over UART using the
// C28DAQ framing protocol. Handles per-array MATLAB-side retransmit requests
// internally up to MAX_RETRIES attempts.
//
// arrayIndex: identifier on the MATLAB side (0..CH_ARRAY_MAX_COUNT-1).
//             Each call within one on_process invocation must use a distinct index.
void c28daq_send_2d_float (uint8_t arrayIndex, float*    data, uint16_t rows, uint16_t cols);
void c28daq_send_2d_uint16(uint8_t arrayIndex, uint16_t* data, uint16_t rows, uint16_t cols);

#endif // UART_DRIVER_H
