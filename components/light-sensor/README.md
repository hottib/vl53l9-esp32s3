# Light Sensor

Wraps the VD6283 ambient light sensor (`sensor-vd6283`) into `light_sensor_task`, a FreeRTOS task that samples channel counts once per tick, derives an on/off decision, and publishes the result on `telemetry`.

## What it does

- `light_sensor_task(void *arg)` takes a `vd6283_module_t *` (created and initialized by the caller, see `main.c`), then loops forever:
  1. Reads raw channel counts via `vd6283_module_read()`, guarded by `lumi_i2c0_mutex` (`lumi_bsp` component) since the VD6283 shares I2C bus 0 with the ToF sensor.
  2. Sums the valid channels (`raw_data.valid_channels` bitmask), excluding the last two (IR/Clear are not part of the visible-light sum) - `CountValue` is a 16.8 fixed-point value, so the integer count is `value >> 8`.
  3. Compares the sum against `light_threshold` (300 counts) to decide `light_on`.
  4. Publishes a `light_data_payload` (sum, on/off flag, and the six raw per-channel counts CH1_R..CH6_IR) via `telemetry_enqueue(TELEMETRY_SOURCE_LIGHT, ...)`.
  5. On a failed read, records it via `bus_diag_i2c_error()` (`bus-diagnostics` component) instead of retrying immediately - the next tick just tries again.
- Runs on a fixed `SAMPLE_RATE_MS` (1000 ms) cadence via `vTaskDelay()`.
- Setting `LIGHT_DEBUG` to `1` (default `0`) prints a per-channel breakdown (channel name, raw count, on/off status) every tick.

## Dependencies

| Component | Used for |
|---|---|
| `sensor-vd6283` | `vd6283_module_t`, `vd6283_module_read()` - the sensor driver itself |
| `lumi_bsp` | `lumi_i2c0_mutex` - VD6283 and the ToF sensor share I2C bus 0 |
| `bus-diagnostics` | `bus_diag_i2c_error()` - I2C failure counters surfaced in system health telemetry |
| `telemetry` | `light_data_payload`, `telemetry_enqueue()` |

## Not owned by this component

Sensor init (`vd6283_module_init()`) and task creation (`xTaskCreatePinnedToCore`) stay in `main.c`, matching every other sensor task in this firmware (see the root `README.md` project structure) - this component only owns the sampling loop.
