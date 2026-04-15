#ifndef CHANNEL_IDS_H
#define CHANNEL_IDS_H

// ── C28DAQ wire protocol constants ───────────────────────────────────────────
// Keep this file in sync with the MATLAB host (config.m + readPacket.m).
// Numeric values are part of the wire protocol — do not renumber casually.

// ── Channel IDs ──────────────────────────────────────────────────────────────
// 0–29   reserved for raw single-sample channels (ADC, timer, etc.)
// 30     reserved for status/control packets
// 40–71  reserved for 2D arrays (CH_ARRAY_BASE + array index, max 32 arrays)
#define CH_ADC_A0           0
#define CH_ADC_A1           1
#define CH_ADC_A2           2
#define CH_ADC_B0           3
#define CH_ADC_B1           4
#define CH_ADC_B2           5
#define CH_CPU_TIMER        20

#define CH_STATUS_BITS      30

#define CH_ARRAY_BASE       40
#define CH_ARRAY_MAX_COUNT  32      // channels 40..71
#define CH_ARRAY(idx)       ((uint8_t)(CH_ARRAY_BASE + (idx)))

// ── MATLAB → DSP commands (single raw byte, not a framed packet) ─────────────
#define CMD_REQUEST         0x01    // request one collect/process/transmit cycle
#define CMD_HALT            0x02    // exit the firmware command loop
#define CMD_RETRY_ARRAY     0x03    // retransmit one array — followed by index byte

// ── DSP → MATLAB status flags (uint32 payload on CH_STATUS_BITS) ─────────────
// Packed: high16 = context value (cmd echo, array index, etc.), low16 = flag
#define STATUS_ACK          0x0001U // acks a received command — high16 = echoed cmd
#define STATUS_DONE         0x0002U // processing done, arrays follow
#define STATUS_DIM          0x0003U // dim header for one array — high16 = array index
#define STATUS_STOP         0x0004U // end of data stream for this trial
#define STATUS_HALTED       0x0005U // firmware halting — sent before while(1)
#define STATUS_RETRY_ACK    0x0006U // acks CMD_RETRY_ARRAY — high16 = array index

#endif // CHANNEL_IDS_H
