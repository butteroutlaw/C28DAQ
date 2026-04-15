// c28daq.c — C28DAQ library implementation.
//
// Owns: SCI-A UART, ADC-A SOC0, ADC-B SOC0, CPU Timer 0 ISR, heartbeat LED.
// Exposes: c28daq_init / c28daq_run / c28daq_poll (see c28daq.h).
//
// The MATLAB command loop lives in c28daq_run. The user's processing code
// runs inside the on_process callback between STATUS_DONE and STATUS_STOP.

#include "device.h"
#include "sci.h"
#include "gpio.h"
#include "adc.h"
#include "cputimer.h"
#include "interrupt.h"

#include "c28daq.h"
#include "uart_driver.h"
#include "channel_ids.h"

// ── Module state ─────────────────────────────────────────────────────────────
uint16_t adcA0Buf[C28DAQ_NUM_SAMPLES];
uint16_t adcB0Buf[C28DAQ_NUM_SAMPLES];

static c28daq_process_fn s_onProcess     = 0;
static uint16_t          s_heartbeatGpio = C28DAQ_HEARTBEAT_NONE;

static volatile uint16_t s_sampleCount    = 0;
static volatile uint16_t s_collectionDone = 0;

// ── Forward decls ────────────────────────────────────────────────────────────
static void initADC(void);
static void initCPUTimer(void);
static void collectSamples(void);
static void serviceRequest(void);
static inline void heartbeat(uint16_t on);

// ── Timer ISR — fires at 1kHz, fills ADC buffers until a trial fills them ───
__interrupt void c28daq_timerISR(void) {
    if (!s_collectionDone) {
        ADC_forceSOC(ADCA_BASE, ADC_SOC_NUMBER0);
        ADC_forceSOC(ADCB_BASE, ADC_SOC_NUMBER0);
        // Wait for 12-bit conversion: 15-cycle S+H + 10.5-cycle convert at
        // 25 MHz ADC clock ≈ 1 µs. RPT #200 gives 201 NOPs = 2 µs at 100 MHz
        // (2× margin). Max RPT immediate is 255 — don't exceed it.
        __asm(" RPT #200 || NOP");

        adcA0Buf[s_sampleCount] = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0);
        adcB0Buf[s_sampleCount] = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0);

        s_sampleCount++;
        if (s_sampleCount >= C28DAQ_NUM_SAMPLES) {
            s_collectionDone = 1;
        }
    }

    CPUTimer_clearOverflowFlag(CPUTIMER0_BASE);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

// ── Public API ───────────────────────────────────────────────────────────────
c28daq_config_t c28daq_default_config(void) {
    c28daq_config_t cfg;
    cfg.on_process     = 0;
    cfg.heartbeat_gpio = 31;    // D9 on LAUNCHXL-F28379D (D10 = GPIO34, unused)
    cfg.init_uart      = true;
    cfg.init_adc       = true;
    cfg.init_timer     = true;
    return cfg;
}

void c28daq_init(const c28daq_config_t* cfg) {
    s_onProcess     = cfg->on_process;
    s_heartbeatGpio = cfg->heartbeat_gpio;

    if (s_heartbeatGpio != C28DAQ_HEARTBEAT_NONE) {
        GPIO_setPadConfig(s_heartbeatGpio, GPIO_PIN_TYPE_STD);
        GPIO_setDirectionMode(s_heartbeatGpio, GPIO_DIR_MODE_OUT);
        GPIO_writePin(s_heartbeatGpio, 0);
    }

    if (cfg->init_uart)  UART_init();
    if (cfg->init_adc)   initADC();
    if (cfg->init_timer) initCPUTimer();

    Interrupt_register(INT_TIMER0, &c28daq_timerISR);
    Interrupt_enable(INT_TIMER0);
    // Caller is responsible for EINT — we leave global interrupts untouched
    // in case the rest of their init isn't done yet.
}

// Blocking command loop. The 10-second idle timeout on UART_readByteBlocking
// just means we re-check the heartbeat state periodically — it doesn't limit
// how long the DSP will wait for the next MATLAB request.
#define IDLE_POLL_TIMEOUT 10000

void c28daq_run(void) {
    while (1) {
        heartbeat(0);
        uint8_t cmd = UART_readByteBlocking(IDLE_POLL_TIMEOUT);
        if (cmd == 0xFF) continue;  // timeout sentinel — keep waiting

        // ACK: high16 = echoed cmd byte, low16 = STATUS_ACK
        UART_sendUint32(CH_STATUS_BITS, ((uint32_t)cmd << 16) | STATUS_ACK);

        if (cmd == CMD_HALT) {
            UART_sendUint32(CH_STATUS_BITS, STATUS_HALTED);
            heartbeat(0);
            return;
        }
        if (cmd == CMD_REQUEST) {
            serviceRequest();
        }
        // other commands silently ignored after ACK
    }
}

c28daq_poll_result_t c28daq_poll(void) {
    uint8_t cmd = UART_readByteNonBlocking();
    if (cmd == 0xFF) return C28DAQ_POLL_IDLE;

    UART_sendUint32(CH_STATUS_BITS, ((uint32_t)cmd << 16) | STATUS_ACK);

    if (cmd == CMD_HALT) {
        UART_sendUint32(CH_STATUS_BITS, STATUS_HALTED);
        heartbeat(0);
        return C28DAQ_POLL_HALTED;
    }
    if (cmd == CMD_REQUEST) {
        serviceRequest();
        return C28DAQ_POLL_SERVICED;
    }
    return C28DAQ_POLL_IDLE;  // unknown command — ACKed, no action
}

// ── Internal ─────────────────────────────────────────────────────────────────
static void serviceRequest(void) {
    heartbeat(1);
    collectSamples();
    UART_sendUint32(CH_STATUS_BITS, STATUS_DONE);
    if (s_onProcess) s_onProcess();
    UART_sendUint32(CH_STATUS_BITS, STATUS_STOP);
    heartbeat(0);
}

static void collectSamples(void) {
    DINT;
    s_sampleCount    = 0;
    s_collectionDone = 0;
    EINT;
    while (!s_collectionDone);  // ISR fills buffers; spin until done
}

static inline void heartbeat(uint16_t on) {
    if (s_heartbeatGpio != C28DAQ_HEARTBEAT_NONE) {
        GPIO_writePin(s_heartbeatGpio, on);
    }
}

static void initADC(void) {
    ADC_setPrescaler(ADCA_BASE, ADC_CLK_DIV_4_0);
    ADC_setPrescaler(ADCB_BASE, ADC_CLK_DIV_4_0);
    ADC_setMode(ADCA_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setMode(ADCB_BASE, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(ADCA_BASE, ADC_PULSE_END_OF_CONV);
    ADC_setInterruptPulseMode(ADCB_BASE, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(ADCA_BASE);
    ADC_enableConverter(ADCB_BASE);
    DEVICE_DELAY_US(1000);  // mandatory powerup delay per F28379D datasheet §15.3
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_SW_ONLY, ADC_CH_ADCIN0, 15);
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_SW_ONLY, ADC_CH_ADCIN0, 15);
}

#define TIMER0_FREQ_HZ  1000
#define TIMER0_PERIOD   (100000000UL / TIMER0_FREQ_HZ)  // 100 MHz / 1 kHz = 100,000

static void initCPUTimer(void) {
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_setPeriod(CPUTIMER0_BASE, TIMER0_PERIOD);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
}
