#ifndef C28DAQ_H
#define C28DAQ_H

// c28daq.h — public API for the C28DAQ library.
//
// Drop c28daq.c/.h, uart_driver.c/.h, and channel_ids.h into your CCS project,
// then from your own main.c:
//
//     #include "c28daq.h"
//
//     void my_process(void) {
//         // fresh ADC samples are in adcA0Buf[] and adcB0Buf[]
//         c28daq_send_2d_float(0, my_buf, rows, cols);
//     }
//
//     void main(void) {
//         Device_init();
//         Device_initGPIO();
//         Interrupt_initModule();
//         Interrupt_initVectorTable();
//
//         c28daq_config_t cfg = c28daq_default_config();
//         cfg.on_process = my_process;
//         c28daq_init(&cfg);
//
//         EINT;
//         c28daq_run();   // blocking — or use c28daq_poll() in your own loop
//     }

#include <stdint.h>
#include <stdbool.h>
#include "uart_driver.h"    // re-exports c28daq_send_2d_float / c28daq_send_2d_uint16

// ── Configuration ────────────────────────────────────────────────────────────
#define C28DAQ_NUM_SAMPLES      1000    // ADC samples collected per trial
#define C28DAQ_HEARTBEAT_NONE   0xFFFF  // pass as heartbeat_gpio to disable the LED

// User callback. Invoked once per CMD_REQUEST, between STATUS_DONE and STATUS_STOP.
// Fresh ADC samples are in adcA0Buf[] / adcB0Buf[] by the time this is called.
// Call c28daq_send_2d_float() / c28daq_send_2d_uint16() here for each array you
// want to appear in MATLAB's results{trial, idx+1} cells.
typedef void (*c28daq_process_fn)(void);

typedef struct {
    // Required: pointer to your processing callback (NULL = library sends no data).
    c28daq_process_fn on_process;

    // GPIO pin toggled while a trial is active (on = busy, off = idle).
    // Default 31 = D9 on LAUNCHXL-F28379D. Set to C28DAQ_HEARTBEAT_NONE to disable.
    uint16_t heartbeat_gpio;

    // Peripheral ownership flags. Set to false for any subsystem your own code
    // already initializes, so c28daq_init doesn't clobber it.
    bool init_uart;     // SCI-A on GPIO42/43 at 115200 8N1
    bool init_adc;      // ADC-A SOC0 + ADC-B SOC0, 12-bit, SW-triggered
    bool init_timer;    // CPU Timer 0 at 1 kHz driving the sample ISR
} c28daq_config_t;

// ── ADC sample buffers ───────────────────────────────────────────────────────
// Filled at 1 kHz by the C28DAQ timer ISR while a trial is active. Read these
// from inside your on_process callback; they're stable until the next trial.
extern uint16_t adcA0Buf[C28DAQ_NUM_SAMPLES];
extern uint16_t adcB0Buf[C28DAQ_NUM_SAMPLES];

// ── Public API ───────────────────────────────────────────────────────────────
// Return a config struct with sensible defaults:
//   on_process = NULL  (you must override this)
//   heartbeat_gpio = 31  (D9 on LAUNCHXL-F28379D)
//   init_uart/adc/timer = true
c28daq_config_t c28daq_default_config(void);

// Set up peripherals and register the 1 kHz sample ISR. Call AFTER:
//   Device_init()
//   Device_initGPIO()
//   Interrupt_initModule()
//   Interrupt_initVectorTable()
// Does NOT call EINT — you enable global interrupts yourself after c28daq_init.
void c28daq_init(const c28daq_config_t* cfg);

// Blocking MATLAB command loop. Services CMD_REQUEST and CMD_HALT. Returns only
// when CMD_HALT arrives from MATLAB. Equivalent to an infinite poll loop.
void c28daq_run(void);

// Non-blocking single-iteration service. Checks for one MATLAB command and
// handles it if present, then returns. Call regularly from your own main loop
// when you have other work to do between trials.
//
// NOTE: servicing a CMD_REQUEST blocks for ~1 second (sample collection +
// transmit). If you need to keep other deadlines during a trial, don't use this.
typedef enum {
    C28DAQ_POLL_IDLE     = 0,   // no byte available
    C28DAQ_POLL_SERVICED = 1,   // handled one CMD_REQUEST
    C28DAQ_POLL_HALTED   = 2,   // received CMD_HALT; stop calling poll
} c28daq_poll_result_t;

c28daq_poll_result_t c28daq_poll(void);

#endif // C28DAQ_H
