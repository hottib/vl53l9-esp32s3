# sensor-vl53l9

VL53L9CX (STEVAL-VL53L9) driver for ESP-IDF, ported from the VL53L9onESP project.

| Path | Content |
|---|---|
| `include/vl53l9_module.h` | Public API (only header the application needs) |
| `source/vl53l9_module.c` | ESP platform layer (XSHUT, AP_CLK via LEDC, I2C), ST platform functions, module API |
| `vendor/` | ST VL53L9CX core driver v1.0.0 + FW patch 0.17, unchanged (BSD-3, see `PROVENANCE.md`) |

All setup values (pins, I2C, AP_CLK, binning, period, exposure) are passed in by the
application - nothing comes from sdkconfig. In the MVP they live at the top of `main/main.c`.

## Sharing 0x29 with the VL53L8

`vl53l9_module_create()` drives XSHUT low before anything touches the bus. While the
VL53L9 is in standby, `main.c` moves the VL53L8 to another address (default 0x30), checks
that 0x29 is free, and only then releases XSHUT. The VL53L8 address is volatile: it is
kept across an ESP reset (handled) but lost on a power cycle.

## Hardware notes

- STEVAL jumper JP3/J3 (Host IO Select) on 1-2 = 3V3.
- R25 fitted (on-board 12 MHz oscillator off) -> the ESP supplies AP_CLK (10 MHz, LEDC). R23 must be fitted.
- Ranging draws up to ~1 A peak on 3V3: separate 3.3 V supply, common GND.
- Frames: `#F,<frame>,<w>,<h>,<temp_c>,<w*h x 4 hex digits>` on the console, viewer:
  `python tools/view_frames.py COMx` from the VL53L9onESP repo (921600 baud).
