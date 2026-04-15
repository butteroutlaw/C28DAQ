# C28DAQ

A lightweight MATLAB ↔ TI F28379D library for sending 2D arrays over UART.

MATLAB drives a TMS320F28379D DSP (LAUNCHXL-F28379D LaunchPad) over a serial
link. Each `c28daq()` call asks the DSP to collect ADC samples, run your
signal-processing code, and stream the resulting 2D arrays back. The DSP
firmware never resets between trials — safe for power-electronics rigs where
restarting a converter is dangerous.

## What you get

```matlab
results = c28daq();      % 1 trial — returns 1×N cell array of 2D matrices
results = c28daq(5);     % 5 trials — returns 5×N cell array
c28daq_halt();           % stop the firmware (MCU stays powered)
```

Up to 32 arrays per trial. The DSP picks the size and type of each.

## Layout

One repo, two subfolders. The MATLAB host code and the CCS firmware project
live next to each other:

```
C28DAQ/                           ← repo root
├── README.md
├── .gitignore
├── matlab/                       ← MATLAB host code
│   ├── config.m                  ← edit this on each new machine
│   ├── c28daq.m                  ← main entry point
│   ├── c28daq_halt.m
│   ├── readPacket.m
│   └── setup.m
└── firmware/                     ← CCS project (import this into CCS)
    ├── c28daq.c/.h               ← library: init, ISR, command loop
    ├── main.c                    ← example user main (replace or edit)
    ├── uart_driver.c/.h          ← packet framing + SCI-A driver
    ├── channel_ids.h             ← wire-protocol constants
    ├── 2837xD_RAM_lnk_cpu1.cmd
    ├── device.c
    └── targetConfigs/TMS320F28379D.ccxml
```

## Installing on a new machine

You need: Code Composer Studio (12.x tested), C2000Ware (5.x+), MATLAB R2020a+.

1. **Clone the repo** anywhere on disk. Both `matlab/` and `firmware/` stay
   inside the repo — no copying out.
2. **Import `firmware/` into a CCS workspace** as an existing project
   (File → Import → Code Composer Studio → CCS Projects, browse to the
   `firmware/` subfolder, tick the project, Finish).
3. **Define the `C2000WARE_ROOT` build variable in CCS** so the project can
   find driverlib and device-support headers on any machine:
   - Window → Preferences → C/C++ → Build → Build Variables → Add…
   - Name: `C2000WARE_ROOT`, Type: `Directory`,
     Value: your C2000Ware install (e.g. `C:/ti/C2000Ware_6_00_01_00`)
   Then build the project — it produces `firmware/Debug/C28DAQ.out`.
4. **Edit `matlab/config.m`** with three values:
   - `DSS_PATH`     — folder containing `dss.bat` (e.g.
     `C:\ti\ccs1220\ccs\ccs_base\scripting\bin`)
   - `PROJECT_PATH` — absolute path to the `firmware/` subfolder of this repo
   - `COM_PORT`     — XDS100v2 serial port (Windows Device Manager → "Ports")
5. **In MATLAB**:
   ```matlab
   cd path/to/C28DAQ/matlab
   setup                  % adds matlab/ to path, validates config
   c28daq                 % run 1 trial
   ```

`setup` checks that DSS, the CCS project, and the COM port all exist, and
prints any problems to fix.

## Customizing what the DSP sends

Two usage patterns:

### A. Quick start — edit the example `main.c`

The shipped `firmware/main.c` is a minimal example. Edit `my_process_data()`
and replace the example sends with whatever you need:

```c
c28daq_send_2d_float(idx, ptr, rows, cols);    // float32 array
c28daq_send_2d_uint16(idx, ptr, rows, cols);   // uint16  array
```

`idx` is the array's identifier on the MATLAB side (0..31). Each cell in the
returned `results{trial, idx+1}` is the array sent at that index. Send any
number of arrays in any order; the framework wraps the call with DONE/STOP.

The ADC buffers `adcA0Buf[]` and `adcB0Buf[]` hold `C28DAQ_NUM_SAMPLES` (1000)
fresh samples from `ADCINA0` and `ADCINB0` by the time your callback runs.

After editing, rebuild in CCS. The next `c28daq()` call will flash and run
the new firmware automatically.

### B. Library integration — drop into your own project

If you already have a firmware project with its own `main.c`, copy these five
files into your project and call the C28DAQ library from your existing code:

```
c28daq.c / c28daq.h         ← library (owns ISR, command loop, init)
uart_driver.c / uart_driver.h   ← packet framing + SCI-A driver
channel_ids.h               ← wire-protocol constants (match MATLAB side)
```

Then in your own `main.c`:

```c
#include "c28daq.h"

void my_process(void) {
    // fresh ADC samples are in adcA0Buf[] / adcB0Buf[]
    c28daq_send_2d_float(0, my_buffer, rows, cols);
}

void main(void) {
    Device_init();
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    c28daq_config_t cfg = c28daq_default_config();
    cfg.on_process = my_process;
    c28daq_init(&cfg);

    EINT;
    c28daq_run();   // blocking — use c28daq_poll() instead for cooperative
}
```

The library owns **SCI-A (GPIO 42/43), ADC-A SOC0, ADC-B SOC0, CPU Timer 0,
and one heartbeat GPIO** (default 31). If your program already initializes any
of these, disable the corresponding flag in the config:

```c
cfg.init_uart  = false;   // you're providing SCI-A yourself
cfg.init_adc   = false;   // you've already set up ADC-A0/B0
cfg.init_timer = false;   // you'll drive c28daq's sampling some other way
cfg.heartbeat_gpio = C28DAQ_HEARTBEAT_NONE;  // no LED
```

For cooperative integration (your own main loop runs other code between
trials), replace `c28daq_run()` with periodic calls to `c28daq_poll()`:

```c
EINT;
while (1) {
    c28daq_poll_result_t r = c28daq_poll();
    if (r == C28DAQ_POLL_HALTED) break;
    // your own periodic work here — note: a single c28daq_poll() can
    // block for ~1 second while collecting + transmitting a trial
}
```

## Wire protocol

Every packet is exactly 9 bytes:

| Byte | Field        | Notes                                |
| ---- | ------------ | ------------------------------------ |
| 0    | `0xAA`       | header                               |
| 1    | channel_id   | 0–255 (see `channel_ids.h`)          |
| 2    | data_type    | 0=u16, 1=i16, 2=f32, 3=u32           |
| 3–6  | payload      | LSB first, zero-padded               |
| 7    | checksum     | XOR of bytes 1–6                     |
| 8    | `0x55`       | terminator                           |

MATLAB → DSP commands are single raw bytes (`0x01` request, `0x02` halt,
`0x03` retry-array followed by an index byte). On checksum failure, MATLAB
sends `CMD_RETRY_ARRAY + idx` and the DSP retransmits the array. Up to 3
retries per array before failure.

## Hardware setup

- Board: LAUNCHXL-F28379D (XDS100v2 USB debug probe onboard)
- UART: SCI-A, GPIO42=TX, GPIO43=RX, 115200 8N1
- ADC: ADCINA0 + ADCINB0, 12-bit, sampled at 1 kHz by CPU Timer 0
- Heartbeat: D9 LED (GPIO31) on while a trial is running, off when idle.
  D10 (GPIO34) is unrelated to firmware state.

## C2000 quirks the code handles for you

- `uint8_t` occupies a 16-bit word on C2000. `UART_sendPacket` extracts each
  field explicitly via `uint16_t*` casts; do not iterate raw struct memory.
- `device.h` declares `DEVICE_SYSCLK_FREQ = 200 MHz` but the PLL config gives
  100 MHz. `#define NDEBUG` at the top of `main.c` suppresses the resulting
  `Device_init()` assertion failure.
- Driverlib's `SCI_setConfig` / `SCI_disableFIFO` produce a broken UART on
  C2000Ware 6.x. `UART_init()` writes the SCI registers directly. The TX FIFO
  is left in its default enabled state — touching `SCIFFTX` breaks TX.
- The default linker script puts `.ebss` in `RAMLS5` only (0x800 words).
  `2837xD_RAM_lnk_cpu1.cmd` has been modified to spread it across
  `RAMM1 | RAMLS5 | RAMGS0..2` to fit the ADC and output buffers.

## Files at a glance

| File              | Purpose                                       |
| ----------------- | --------------------------------------------- |
| `config.m`        | Per-machine paths and COM port (edit this)    |
| `setup.m`         | Add to path, validate config                  |
| `c28daq.m`        | Run trials, return arrays, plot, save         |
| `c28daq_halt.m`   | Halt firmware cleanly without cutting power   |
| `readPacket.m`    | Decode one 9-byte frame                       |
| `c28daq.c/.h`     | Library: init, 1 kHz sample ISR, command loop |
| `main.c`          | Example user main — replace for library use   |
| `uart_driver.c`   | SCI-A driver + framed packet TX/RX            |
| `channel_ids.h`   | Wire-protocol constants (must match MATLAB)   |
