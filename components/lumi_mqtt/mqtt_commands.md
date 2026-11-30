# MQTT interface

How the IGC sensor device talks MQTT: what it publishes, and which commands
it accepts. `<device_id>` is `CONFIG_MVP_MQTT_DEVICE_ID` (e.g. `lumi-lift-002`).

## Topic overview

| topic                                     | direction       | purpose                                                         | status      |
|-------------------------------------------|-----------------|-----------------------------------------------------------------|-------------|
| `elevators/<device_id>/telemetry/<sensor>` | device → cloud | sensor data and predictions of one sensor task                 | implemented |
| `elevators/<device_id>/heartbeat`          | device → cloud | sign of life, once per second                                  | implemented |
| `elevators/<device_id>/status`             | device → cloud | `{"online":true/false}`, retained, `false` is the last will    | implemented |
| `elevators/<device_id>/sensors`            | cloud → device | payload level per sensor (`off`, `compact`, `full`)            | implemented |
| `elevators/<device_id>/sensors/state`      | device → cloud | answer to `sensors`: payload level of all sensors (retained)   | implemented |
| `elevators/<device_id>/<sensor>`           | cloud → device | config and debug commands for one sensor task, or the device   | `tof`, `imu`, `system` implemented, rest **planned** |
| `elevators/<device_id>/<sensor>/state`     | device → cloud | answer to `<sensor>`: current config of that sensor (retained) | `tof`, `imu` implemented, rest **planned** |

All commands share one format: a flat JSON object of `"<key>": <value>`
pairs, several pairs per message, at most 512 bytes. Every pair is applied on
its own, so one bad pair does not block the others. Anything invalid is
logged and counted (see [Invalid commands](#invalid-commands)).

---

## `telemetry/<sensor>`

Published by the device, one message per sample, QoS 1, not retained. What
each message contains depends on the sensor's payload level (see `sensors`).

| sensor key | topic                                     | default rate |
|------------|-------------------------------------------|--------------|
| `tof`      | `elevators/<device_id>/telemetry/tof`     | 1 /s         |
| `imu`      | `elevators/<device_id>/telemetry/imu`     | 20 /s        |
| `light`    | `elevators/<device_id>/telemetry/light`   | 1 /s         |
| `baro`     | `elevators/<device_id>/telemetry/baro`    | ~1 /s        |
| `radar`    | `elevators/<device_id>/telemetry/radar`   | 1 /s         |
| `health`   | `elevators/<device_id>/telemetry/system`  | every 30 s   |

Every payload carries `message_id`, `timestamp` (ms) and `schemaVersion`.
The fields are defined in
[telemetry_types.h](../telemetry/include/telemetry_types.h).

Example (`radar`, compact):

```
elevators/lumi-lift-002/telemetry/radar  {"message_id":42,"timestamp":1759651200000,"presence":1,"schemaVersion":1}
```

---

## `heartbeat`

Published by `mqtt_task` while connected, every
`CONFIG_MVP_MQTT_HEARTBEAT_INTERVAL_MS` (default 1000 ms, 0 = off), QoS 0,
not retained. It is the device's sign of life: compact telemetry is
deduplicated and can stay silent for a long time.

```
elevators/lumi-lift-002/heartbeat  {"message_id":1234,"timestamp":1759651200000,"uptime_s":1234}
```

- `message_id` counts every due beat, including those skipped while offline,
  so a gap means missed beats. It restarts at 0 after a reboot, as does
  `uptime_s`.
- It is sent from the same loop that publishes telemetry, so it also shows
  that the telemetry path is not stuck. It does not show that the sensor
  tasks are running; for that see `sensor_diag` in `telemetry/system`.

## `status`

Retained. The device publishes `{"online":true}` (QoS 1) on every connect.
`{"online":false}` is the MQTT last will: the broker publishes it when the
connection drops without a clean disconnect or the device misses the
keepalive (30 s; the broker waits ~1.5 × keepalive, so up to ~45 s).

```
elevators/lumi-lift-002/status  {"online":false}
```

---

## `sensors`

Sets what the device publishes per sensor. It only affects the MQTT output:
the sensor tasks keep running at every level, because other tasks (floor
predictors, state machine) depend on their data.

Payload: `{"<sensor>": "<level>", ...}`. The sensor keys are `tof`, `imu`,
`light`, `baro`, `radar`, `health`. Levels are case-insensitive.

| level     | effect                                                                 |
|-----------|------------------------------------------------------------------------|
| `full`    | publishes every field                                                  |
| `compact` | publishes only the fields tagged `// compact` in `telemetry_types.h`   |
| `off`     | publishes nothing for that sensor; the task keeps running              |

`{}` changes nothing and only asks for the state. The default level is `full`
(`compact` with `CONFIG_MVP_MQTT_PAYLOAD_DEFAULT_COMPACT`); a retained state
on `sensors/state` overrides it after a reboot.

Example:

```
elevators/lumi-lift-002/sensors  {"tof": "full", "radar": "compact", "imu": "off"}
```

---

## `sensors/state`

The device's answer to every message on `sensors`, including rejected ones:
the resulting level of **all** sensors. Published with QoS 1 and retained; at
boot the device reads it back to restore the levels it had before the reboot.

Example:

```
elevators/lumi-lift-002/sensors/state  {"tof":"full","imu":"off","light":"full","baro":"full","radar":"compact","health":"full"}
```

---

## `<sensor>` (config and debug) — planned

> **Partly implemented:** only `system`, `tof` and `imu` (`calibrate_gravity`) are implemented. The other
> topics specify the interface; the firmware does not subscribe to them yet.

One topic per sensor task, plus `system` for the whole device:

```
elevators/<device_id>/<sensor>      <sensor> = system | tof | imu | baro | light | radar
```

Payload: `{"<command>": <value>, ...}`, commands as keys, several per
message. Commands without an argument take `true`.

Common rules:

- **Answer:** every message is answered on
  `elevators/<device_id>/<sensor>/state` with the full current config of that
  sensor (QoS 1, retained). `{}` changes nothing and only asks for it.
- **Persistent:** settings are stored in NVS and survive a reboot.
- There is no per-task stop or restart; to restart, reboot the whole device
  via `system`.

### `system` — implemented

| command  | value  | effect               |
|----------|--------|----------------------|
| `reboot` | `true` | reboots the device   |

- **Answer:** `system/state` with `{"rebooting":true}` if a reboot was
  accepted, otherwise `{"rebooting":false}`. QoS 1, **not** retained.
- **Delay:** the device reboots about 1 s after accepting the command, so the
  answer still goes out. Further `reboot` commands in that second change
  nothing.
- **Never retained:** a retained message on `system` is ignored and counted
  as an invalid command. The broker would deliver it again after every
  connect, and the device would reboot in a loop.
- **Check:** after the reboot, `status` goes `{"online":false}` (last will,
  after the keep-alive timeout) and back to `{"online":true}`, the heartbeat
  counter starts again at 0, and `reset_reason` in `telemetry/system` is `3`
  (`ESP_RST_SW`).

```
elevators/lumi-lift-002/system  {"reboot": true}
```

### `tof` — implemented

| command          | value                  | default | effect                                                            |
|------------------|------------------------|---------|-------------------------------------------------------------------|
| `set_resolution` | `"4x4"`                | `"4x4"` | zone resolution of the VL53L8CX; `"8x8"` is rejected for now      |
| `set_period_ms`  | int [ms], 1000–5000    | 1000    | sampling period of the ToF task                                   |
| `filter1_lb`     | int [mm], 0–4000       | 20      | lower bound of the door detection window                          |
| `filter1_ub`     | int [mm], 0–4000       | 4000    | upper bound of the door detection window                          |
| `filter2_lb`     | int [mm], 0–4000       | 0       | lower bound of filter 2 (stored and reported, not used yet)       |
| `filter2_ub`     | int [mm], 0–4000       | 4000    | upper bound of filter 2 (stored and reported, not used yet)       |
| `max_zones_in_range1` | int, 0–8          | 6       | door is CLOSED when more Group B zones than this are in the filter 1 window |
| `max_zones_in_range2` | int, 0–8          | 6       | the same for the filter 2 window (`door_state2`)                  |

- **Door detection:** a Group B zone counts as "in range" when a valid target
  lies strictly between `filter1_lb` and `filter1_ub`. The door is reported
  CLOSED when more than `max_zones_in_range1` of the 8 Group B zones are in
  range, otherwise OPEN. Filter 2 works the same with `filter2_lb`,
  `filter2_ub` and `max_zones_in_range2`. With `8` the door can never be
  CLOSED.
- **Bounds:** a lower bound must be below its upper bound. The settings of
  one message are applied together, so set both bounds in one message when
  moving a window past the old one. If a bound would cross its partner, none
  of the message's settings are applied (counted as one invalid command).
- **Value errors:** a value out of range or of the wrong type rejects only
  that pair.
- **Query:** an empty payload or `{}` changes nothing and only returns the
  config on `tof/state`.
- **Storage:** settings are stored in NVS (namespace `tof`) and are restored
  at boot.

```
elevators/lumi-lift-002/tof  {"filter1_lb": 20, "filter1_ub": 600, "set_period_ms": 2000}
```

### `imu` — `calibrate_gravity` implemented

| command             | value              | default | effect                                                       | status      |
|---------------------|--------------------|---------|--------------------------------------------------------------|-------------|
| `calibrate_gravity` | `true`             | –       | measures the gravity offset: mean of the raw accel-z over 5 s | implemented |
| `set_framerate`     | number [samples/s] | 20      | sampling rate of the IMU task                                | planned     |

- **Gravity offset:** the IMU task subtracts it [mg] from the filtered
  accel-z before kick detection and velocity integration. Default `1015.0`.
- **Calibration:** the IMU task averages the raw `az` of every sample for
  5 s (~100 samples) and takes the mean as the new offset. The device must
  stand still meanwhile (elevator parked); telemetry keeps running.
- **Rejected result:** a mean outside 800–1200 mg (sensor tilted or moving)
  or fewer than 50 valid samples keeps the old offset and reports
  `"calibration":"failed"`.
- **Answer:** `imu/state` with `{"gravity_offset":<mg>,"calibration":"<status>"}`,
  QoS 1, retained. `<status>` is `none` (no calibration since boot),
  `running`, `done` or `failed`. A calibration is answered twice: right away
  with `running`, and again with `done`/`failed` when it has finished.
- **Already running:** another `calibrate_gravity` while one runs changes
  nothing (not counted as invalid).
- **Never retained:** a retained `calibrate_gravity` is ignored and counted as
  an invalid command; the broker would deliver it after every connect and
  recalibrate at a random moment.
- **Storage:** the offset is stored in NVS (namespace `imu`) and restored at
  boot.
- **Query:** an empty payload or `{}` only returns the state on `imu/state`.

```
elevators/lumi-lift-002/imu  {"calibrate_gravity": true}
elevators/lumi-lift-002/imu/state  {"gravity_offset":1015.0,"calibration":"running"}
elevators/lumi-lift-002/imu/state  {"gravity_offset":1008.6,"calibration":"done"}
```

### `baro`

| command        | value       | default | effect                                                   |
|----------------|-------------|---------|----------------------------------------------------------|
| `set_ref_temp` | number [°C] | 15.0    | reference temperature for the pressure → altitude formula |

```
elevators/lumi-lift-002/baro  {"set_ref_temp": 21.5}
```

### `light`

| command         | value              | default | effect                                              |
|-----------------|--------------------|---------|-----------------------------------------------------|
| `set_threshold` | int [counts]       | 150     | channel sum at or above which `light_on` is true    |
| `set_framerate` | number [samples/s] | 1       | sampling rate of the light task                     |

```
elevators/lumi-lift-002/light  {"set_threshold": 300, "set_framerate": 0.1}
```

### `radar`

| command               | value  | default | effect                                   |
|-----------------------|--------|---------|------------------------------------------|
| `set_micro_threshold` | number | 0.04    | energy threshold for micro presence      |
| `set_macro_threshold` | number | 2.0     | energy threshold for macro presence      |

```
elevators/lumi-lift-002/radar  {"set_micro_threshold": 0.05}
```

---

## `<sensor>/state` — planned (`tof/state`, `imu/state` implemented)

The device's answer to every message on `<sensor>`, including rejected ones:
all settings of that sensor. QoS 1, retained.

Example (answer to the first `tof` example above):

```
elevators/lumi-lift-002/tof/state  {"resolution":"4x4","period_ms":2000,"filter1_lb":20,"filter1_ub":600,"filter2_lb":0,"filter2_ub":4000,"max_zones_in_range1":6,"max_zones_in_range2":6}
```

Example (answer to the `light` example above):

```
elevators/lumi-lift-002/light/state  {"threshold":300,"framerate":0.1}
```

---

## Invalid commands

Anything the device cannot act on is logged as a warning
(`Invalid command: ...`) and counted in `invalid_command_count` of the
`system` telemetry (counts since boot). The message is still answered on the
matching state topic, which shows the state that actually resulted.

| what was sent                                                                                            | counted as                     |
|----------------------------------------------------------------------------------------------------------|--------------------------------|
| not one flat JSON object: not JSON, empty, array or bare value, nested object, text after the closing `}` | 1 per message, nothing applied |
| payload larger than 512 bytes                                                                            | 1 per message, nothing applied |
| unknown key, e.g. `{"foo": "full"}`                                                                      | 1 per pair                     |
| invalid value, e.g. `{"tof": "on"}`, `{"tof": 5}`                                                        | 1 per pair                     |

---

# Details

## `sensors`: implementation notes

The message is handled by `mqtt_sensors_handle_command()` in
[src/mqtt_cmd_sensors.c](src/mqtt_cmd_sensors.c). The newest command wins, so a sensor that was
turned `off` is published again by sending it `compact` or `full`.

About the state answer on `sensors/state`:

- **Every message is answered**, including rejected ones. A payload that
  arrives in several fragments is answered once.
- **QoS 1, retained.** A subscriber that connects later sees the last state
  immediately. While the device is offline the retained state can be stale;
  there is no last-will message.
- **No feedback loop.** Commands arrive on `.../sensors`; MQTT matches topics
  level by level, so `.../sensors/state` never reaches that subscription. The
  device listens on the state topic only briefly at boot, never while running.
- **Broker permissions:** the device's account must be allowed to publish
  *and subscribe* to `elevators/<device_id>/sensors/state`, in addition to
  `telemetry/#`, and the broker must support retained messages.
- If an answer cannot be queued it is dropped and counted in
  `mqtt_send_failures`; ask again with `{}`.

## State after a reboot

The payload levels survive reboots through the retained message on
`sensors/state`. On every start, before it sends any telemetry, the device

1. connects and subscribes to `elevators/<device_id>/sensors/state`,
2. receives the retained state the broker holds for it,
3. applies it exactly like a command, then unsubscribes again,
4. publishes the resulting state on the same topic.

So a sensor that was `off` or `compact` before the reboot is silent or
reduced from the very first message.

- **No retained state** (first boot, or cleared): after 2 seconds the device
  keeps its defaults and publishes them as the initial state. Telemetry is
  held back for those 2 seconds.
- **The retained state wins over the menuconfig default.** To go back to the
  defaults, clear the retained message and reboot:
  `mosquitto_pub -h <host> -u <user> -P <password> -t elevators/<device_id>/sensors/state -n -r`
- **A corrupt retained state** is validated like a command: valid pairs are
  applied, the rest is logged and counted, and the state published in step 4
  overwrites the corrupt message.
- Only a power-up or reset does this. A re-established MQTT connection keeps
  the current state.

To see it work: set a distinctive state (`{"tof": "compact", "radar": "off"}`),
reset the device, then run `python "mqtt test/check_response.py" --host <host>`.
It must report the same state, and its `before` line shows the retained
message the device published while booting.

## Payload size (full/compact)

Which fields belong to `compact` is marked directly on the structs in
[telemetry_types.h](../telemetry/include/telemetry_types.h) with a
`// compact` comment. The JSON is built in `mqtt_payload_build()`
([src/mqtt_payload.c](src/mqtt_payload.c)) and kept in sync with the tags by hand.

The default level is set in `idf.py menuconfig` (MVP Sensor Device
Configuration -> MQTT / Cloud -> "Default telemetry payloads to compact mode").

| topic    | compact keeps                                                        |
|----------|----------------------------------------------------------------------|
| `tof`    | `door_state` only                                                    |
| `imu`    | `moving` only                                                        |
| `light`  | `on` only                                                            |
| `baro`   | `*_pred_floor_clip`/`*_pred_trip` for all 4 predictors (`schemaVersion` 2; v1 also had `pressure_avg`) |
| `radar`  | `presence` only                                                      |
| `system` | `boot_count`, `reset_reason`, heap stats, `wifi_rssi`, `wifi_send_failures`, `invalid_command_count`, `cpu_temperature_c` |

### Deduplication in compact mode

In `compact` mode a message is only published when its content differs from
the last one published for that sensor. `message_id` and `timestamp` are
ignored for the comparison. Consequences:

- `message_id` has gaps in compact mode; a gap does not mean a lost message.
- A silent topic means "unchanged", not "device offline". Use `heartbeat`
  (or `status`) as sign of life.
- Telemetry is not retained, so a subscriber that connects later only sees a
  sensor's value once it changes. To bound that wait, set
  `CONFIG_MVP_MQTT_COMPACT_REPUBLISH_S` (default 0 = off): an unchanged value
  is then published again once it is that many seconds old.
- Every sensor publishes its current value once after each (re)connect to the
  broker and after switching it to `compact` (from `full` or `off`).
- `full` mode and `system` (health) are never deduplicated.

## Testing

Using `mosquitto_pub`:

```bash
mosquitto_pub -h 192.168.0.54 -p 1883 \
  -u <mqtt_username> -P <mqtt_password> \
  -t "elevators/lumi-lift-002/sensors" -m '{"tof": "off"}'
```

Or with Python (`pip install paho-mqtt`), see
[mqtt test/sendCommand.py](<../../mqtt test/sendCommand.py>):

```python
import json
import paho.mqtt.publish as publish

publish.single(
    "elevators/lumi-lift-002/sensors",
    payload=json.dumps({"tof": "compact", "radar": "off"}),
    hostname="192.168.0.54",
    port=1883,
    auth={"username": "<mqtt_username>", "password": "<mqtt_password>"},
)
```

Broker host, device ID, and credentials come from this project's
`sdkconfig` (`CONFIG_MVP_MQTT_URI`, `CONFIG_MVP_MQTT_DEVICE_ID`,
`CONFIG_MVP_MQTT_USERNAME`, `CONFIG_MVP_MQTT_PASSWORD`).

To see the device's answer, subscribe to the state topic before sending:

```bash
mosquitto_sub -h 192.168.0.54 -p 1883 \
  -u <mqtt_username> -P <mqtt_password> \
  -t "elevators/lumi-lift-002/sensors/state" -v
```

Or watch the serial monitor (`idf.py monitor`):

```
I (12345) mqtt_mod: Sensor 'tof' -> compact
I (12346) mqtt_mod: Sensor 'radar' -> off
W (12347) mqtt_mod: Invalid command: sensor 'tof' has unknown command 'on'
```

An automated end-to-end check against a live device (off/full round trips,
proof that `off` leaves the sensor task running, compact/full payload shapes,
the state answer, fuzzing of the command topic, reboot detection via
`boot_id`) lives in [mqtt test/test_task_control.py](<../../mqtt test/test_task_control.py>).


# weiteres

[] SYSTEM / HEALTH Namen klären 
-> Health (Heartbeat integrieren) 
-> Sende redunanzen raus
[] dashboard will häufig, dass ich mich reconnecte
[] Matrix wird in Grafana nich aktualisiert. 
