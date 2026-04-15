// main.c — EXAMPLE user program showing how to use the C28DAQ library.
//
// Replace this file with your own main when integrating C28DAQ into your
// project. The pattern is:
//
//   1. Your usual boot: Device_init, Device_initGPIO, interrupt table setup
//   2. Build a c28daq_config_t and set on_process to your callback
//   3. c28daq_init(&cfg)
//   4. EINT (and any other global interrupt enables your code needs)
//   5. c28daq_run()   — or c28daq_poll() in your own main loop
//
// Your signal processing lives in the on_process callback. Each call to
// c28daq_send_2d_float/uint16(idx, ptr, rows, cols) sends one array to MATLAB;
// MATLAB receives it in results{trial, idx+1}.
//
// ── The arrays below are deterministic TEST PATTERNS, not real signal
//    processing. They exist so you can verify the library end-to-end:
//
//   idx 0: ramp 0..999 as 10×100 float   → checks row-major layout + dims
//   idx 1: constant 42.0 as 5×5 float    → trivial eyeball check
//   idx 2: small known matrix 2×3 float  → row-major verification
//   idx 3: trial counter as 1×1 uint16   → verifies per-trial state advances
//   idx 4: 10 Hz sine as 1×1000 float    → visual sanity check (plot it)
//   idx 5: ramp 0..999 as 2×500 uint16   → verifies uint16 path + big matrix
//
//   Once these all look right in MATLAB, swap in real processing.

#include "device.h"
#include "interrupt.h"
#include "c28daq.h"
#include <math.h>

// ── User buffers ─────────────────────────────────────────────────────────────
static float    rampF[1000];
static float    constF[25];
static float    knownF[6] = { 1.0f, 2.0f, 3.0f,
                              4.0f, 5.0f, 6.0f };
static float    sineF[1000];
static uint16_t rampU[1000];

// ── User code — called once per MATLAB request ──────────────────────────────
static void my_process_data(void) {
    static uint16_t trialCounter = 0;
    uint16_t i;

    // idx 0 — ramp 0,1,2,...,999 as 10×100 float.
    // MATLAB should see results{trial,1}(r,c) == (r-1)*100 + (c-1).
    // If rows/cols are swapped, the ramp won't be monotonic along rows.
    for (i = 0; i < 1000; i++) rampF[i] = (float)i;
    c28daq_send_2d_float(0, rampF, 10, 100);

    // idx 1 — constant 42.0 as 5×5 float.
    // MATLAB should see all(results{trial,2}(:) == 42) → true.
    for (i = 0; i < 25; i++) constF[i] = 42.0f;
    c28daq_send_2d_float(1, constF, 5, 5);

    // idx 2 — known matrix [1 2 3; 4 5 6] as 2×3 float.
    // Tests row-major byte order explicitly. MATLAB should see exactly
    // that matrix; if it sees [1 4; 2 5; 3 6] the MATLAB-side reshape
    // is column-major (wrong).
    c28daq_send_2d_float(2, knownF, 2, 3);

    // idx 3 — trial counter as 1×1 uint16.
    // Verifies trial-to-trial flow: results{n,4} should be n-1 for n trials.
    trialCounter++;
    c28daq_send_2d_uint16(3, &trialCounter, 1, 1);

    // idx 4 — 10 Hz sine sampled at 1 kHz, 1000 pts as 1×1000 float.
    // Plot it: should be 10 full cycles of amplitude 1.0.
    for (i = 0; i < 1000; i++) {
        sineF[i] = sinf(2.0f * 3.14159265f * 10.0f * (float)i / 1000.0f);
    }
    c28daq_send_2d_float(4, sineF, 1, 1000);

    // idx 5 — ramp 0..999 as 2×500 uint16.
    // Exercises the uint16 transport with a larger matrix.
    for (i = 0; i < 1000; i++) rampU[i] = i;
    c28daq_send_2d_uint16(5, rampU, 2, 500);
}

// ── Entry point ──────────────────────────────────────────────────────────────
void main(void) {
    Device_init();
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    c28daq_config_t cfg = c28daq_default_config();
    cfg.on_process = my_process_data;
    c28daq_init(&cfg);

    EINT;
    c28daq_run();   // blocks until MATLAB sends CMD_HALT

    while (1);      // halted — MCU stays powered, no converter restart
}
