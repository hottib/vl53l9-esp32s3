# MQTT Link

The device's only connection to the cloud. It sends sensor telemetry to the MQTT broker and receives the commands that configure the device.

## Main concept

Data flows two ways through one MQTT client:

```
sensor tasks ──telemetry_enqueue()──► telemetry queue ──► mqtt_task ──► JSON ──► elevators/<id>/telemetry/<sensor>

broker ──► elevators/<id>/sensors ──► mqtt_cmd_sensors ──► answer on elevators/<id>/sensors/state
       ──► elevators/<id>/tof     ──► mqtt_cmd_tof     ──► answer on elevators/<id>/tof/state
       ──► elevators/<id>/imu     ──► mqtt_cmd_imu     ──► answer on elevators/<id>/imu/state
       ──► elevators/<id>/system  ──► mqtt_cmd_system  ──► answer on elevators/<id>/system/state
```

- **Outgoing (telemetry):** sensor tasks never talk to MQTT directly. They put a `telemetry_message_t` into the queue from the `telemetry` component. `mqtt_task` takes each message, turns it into JSON and publishes it. If the broker is offline or the client is backed up, messages are dropped instead of queued up: the newest value wins.
- **Incoming (commands):** each command topic has its own handler file. Every handler checks the JSON strictly (flat object, size limit, value ranges) and always answers with the full resulting state, even when the command was invalid. Invalid commands are counted and reported in the health telemetry as `invalid_command_count`.
- **Payload levels:** each sensor publishes at `full`, `compact` or `off`. This only changes what goes over MQTT; the sensor tasks keep collecting full data either way. In `compact` mode `mqtt_task` drops a message whose content (ignoring `message_id` and `timestamp`) equals the last one it published for that sensor; see [mqtt_commands.md](mqtt_commands.md#deduplication-in-compact-mode).
- **Sign of life:** `mqtt_task` publishes `heartbeat` every second (`CONFIG_MVP_MQTT_HEARTBEAT_INTERVAL_MS`) between telemetry messages, and the client sets the last will `{"online":false}` on the retained `status` topic; see [mqtt_commands.md](mqtt_commands.md#heartbeat).
- **Boot-time restore:** the sensor state answer is retained on the broker. After a reboot `mqtt_task` reads it back (waiting up to 2 s) before it sends the first telemetry message, so a sensor that was turned `off` stays silent from the start.
- **Ready flag:** `mqtt_is_ready()` turns true once the restore is done and the queue is being drained. `main.c` waits for it before starting the sensor tasks, so the queue does not overflow while the device connects.

The command format of each topic is documented in [mqtt_commands.md](mqtt_commands.md).

## Files

| File | Contents |
|---|---|
| `include/mqtt.h` | Public API: `mqtt_start_task()`, `mqtt_is_connected()`, `mqtt_is_ready()`, and the counters `mqtt_get_send_failures()` / `mqtt_get_invalid_command_count()`. This is the only header the rest of the firmware uses. |
| `src/mqtt.c` | Core: creates the client, handles connect/disconnect, dispatches incoming messages by topic, and runs the telemetry send loop in `mqtt_task`. Also holds the shared command parser that the handlers use. |
| `src/mqtt_internal.h` | Shared between the source files only: topic names, broker settings from Kconfig, the log tag, and the helpers `mqtt_client()`, `mqtt_count_*()`, `mqtt_parse_command_event()`. |
| `src/mqtt_payload.c/.h` | Turns a telemetry message into JSON at `full` or `compact` level (`mqtt_payload_build()`), plus the topic suffix for each source. Has no MQTT client and no state of its own. The `SCHEMA_VERSION_*` numbers are defined here, next to the format they describe. |
| `src/mqtt_cmd_sensors.c/.h` | The `sensors` topic: holds each sensor's payload level, applies `{"<sensor>": "full" \| "compact" \| "off"}` commands, publishes the retained state, and restores it at boot. |
| `src/mqtt_cmd_tof.c/.h` | The `tof` topic: checks and applies ToF config commands (resolution, period, distance filters) through `tof_module` and answers with the full ToF config. |
| `src/mqtt_cmd_imu.c/.h` | The `imu` topic: `calibrate_gravity` starts the 5 s gravity calibration in `imu_module` (retained requests ignored). Answers with the gravity offset and calibration status on `imu/state`, again when the calibration has finished. |
| `src/mqtt_cmd_system.c/.h` | The `system` topic: device-wide commands, for now only `reboot` (delayed by 1 s, retained messages ignored). Answers on `system/state`, not retained. |

To add a new command topic, add an `src/mqtt_cmd_<name>.c/.h`, subscribe to the topic in `MQTT_EVENT_CONNECTED`, and add one branch to the dispatch in `mqtt_event_handler()` (both in `src/mqtt.c`).

## Configuration

The broker URI, credentials, device ID and the boot default payload level (`MVP_MQTT_PAYLOAD_DEFAULT_COMPACT`) are set with `idf.py menuconfig` under **MVP Sensor Device Configuration → MQTT / Cloud**. These Kconfig options are defined in `main/Kconfig.projbuild`, together with all other device settings. The password only ever goes into the gitignored `sdkconfig`.

## Dependencies

| Component | Used for |
|---|---|
| `telemetry` | `telemetry_message_t`, the payload structs, `telemetry_connectivity_fn_t` |
| `floor-predictor` | `tof_module` config for the `tof` commands, `imu_module` gravity calibration for the `imu` commands |
| `mqtt`, `mbedtls` (ESP-IDF) | MQTT client, TLS certificate bundle |
| `json` (ESP-IDF) | cJSON for parsing commands and building the sensor state |

## Not owned by this component

WiFi stays in `main/wifi.c`. `mqtt_start_task()` takes the connectivity check as a callback (`wifi_is_connected`), so this component does not depend on `main`.
