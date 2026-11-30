# VL53L9 on ESP32-S3

ESP-IDF firmware to bring up the ST **STEVAL-VL53L9** evaluation board with an
**ESP32-S3 DevKit (WROOM-2 N32R16V)** over I²C.

## Layout

| Path | Content |
|---|---|
| `main/` | Application: `main.c`, STEVAL HAL (`steval_hal.c`, AP_CLK via LEDC, XSHUT/INTR), ST platform glue (`st_platform_glue.c`) |
| `components/vl53l9_core/` | ST VL53L9CX core driver v1.0.0 + FW patch 0.17 (BSD-3-Clause, see `PROVENANCE.md`) |
| `examples/minimal/` | Minimal I²C / ID bring-up |
| `examples/bringup_v1/` | First bring-up version incl. frame viewer |
| `tools/view_frames.py` | Host-side viewer for streamed frames |
| `WIRING.md` | Wiring, jumpers, AP_CLK and power notes |

## Build

```sh
idf.py set-target esp32s3
idf.py build flash monitor
```

Developed with ESP-IDF v5.5.1. Project options are in `main/Kconfig.projbuild`
(`idf.py menuconfig`), defaults in `sdkconfig.defaults`.

## Hardware quick notes

- STEVAL jumper JP3/J3 (Host IO Select) on **1-2 = 3V3**.
- J2: SDA→GPIO4, SCL→GPIO5, AP_CLK→GPIO16 (10 MHz from ESP), XSHUT→GPIO6, INTR→GPIO7, SYNC_IN→GPIO15.
- Ranging draws up to ~1 A peak on 3V3: use a separate 3.3 V supply with common GND.

Details in [WIRING.md](WIRING.md).
