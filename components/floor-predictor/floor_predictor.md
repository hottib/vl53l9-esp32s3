# Floor Prediction

Four independent algorithms estimate which floor the elevator is on, all fed by the same BME690 pressure sensor and (for two of them) the same IMU accelerometer. They run side by side in `barometer_module.c` and publish into distinct fields of the same telemetry payload every tick, so their outputs can be compared directly against each other.

`barometer_module.c`, `tof_module.c`, and `imu_module.c` live together in the `floor-predictor` component (`components/floor-predictor/`), since the four predictors below only make sense as a unit: all read pressure, two are gated on the door state `tof_module.c` publishes, and two are gated on the accel kicks `imu_module.c` detects.

| # | Name | Gated by |
|---|------|----------|
| 1 | Barometer Predictor (P) | nothing - pressure trend only |
| 2 | Pressure-Accelerometer Predictor (P_A) | IMU accel-threshold kicks |
| 3 | Pressure-Door-State Predictor (P_D) | door open/close |
| 4 | Combined Predictor (P_D_M) | door open/close AND IMU accel-threshold kicks |

## Shared building blocks

- **`floor_estimator_apply_delta()`** - every predictor turns its altitude delta into a floor step the same way: round to the nearest `FLOOR_HEIGHT` multiple, clip the running floor into `[0, NUMBER_OF_FLOORS-1]`, bump a trip counter on any non-zero step. `FLOOR_HEIGHT`/`NUMBER_OF_FLOORS` are configured in `floor_predictor_config.h`.
- **`classify_altitude_trend()`** - classifies an altitude span as UP/DOWN/STAT against a threshold of `FLOOR_HEIGHT * P_TREND_STEP_FRACTION`. Used by both P (span vs. a lookback sample) and P_A (span vs. the altitude at the moment of a kick).
- **`burst_read_pressure()`** - reads several raw pressure samples over I2C and averages them, skipping failed/invalid reads instead of retrying or counting them as 0 Pa. Used both for the once-per-tick trend sample (predictor P) and for the one-shot door-transition snapshots (predictors P_D/P_D_M).
- **Accel-kick detection (`imu_module.c`)** - the raw, door-independent signal P_A and P_D_M both consume as `g_accel_kick_active`. The IMU's accel-z is EMA-filtered (`filter()`), and a hysteresis counter (`above_threshold_count`) has to stay above `ACCEL_THRESHOLD` for more than `ACCEL_THRESHOLD_COUNT` consecutive samples before a "kick" is reported - this debounces vibration/door-slam noise. Transitions are pushed onto `baro_moving_event_queue` so a kick that starts and ends between two `baro_task` ticks still survives to be seen.

---

## 1. Barometer Predictor (P)

**Idea:** track pressure continuously, no door or motion gating - the "does pressure alone work" baseline. Detect floor changes purely from the shape of the pressure trend.

**State machine:** two states, `IDLE` (resting on a confirmed-stationary plateau) and `MOVING` (a confirmed run is in progress). A per-tick UP/DOWN/STAT label is computed by comparing the newest sample to one from `P_TREND_LOOKBACK_TICKS` ticks ago, then only trusted once `P_TREND_CONFIRM_TICKS` consecutive ticks agree ("confirmed").

| State | Confirmed label | -> State | Action |
|---|---|---|---|
| IDLE | STAT | IDLE | keep baseline ("before" plateau) fresh |
| IDLE | UP / DOWN | MOVING | snapshot baseline as leg start |
| MOVING | STAT | IDLE | commit delta (leg start -> now), refresh baseline |
| MOVING | same direction | MOVING | nothing yet |
| MOVING | opposite direction | MOVING | commit delta (leg start -> now), restart leg from now |

**Details:**
- True continuous 10 Hz sampling isn't practical here (BME690 shares `lumi_i2c1_mutex` with the IMU, and `baro_task` also has to stay responsive to door events). Instead, once per ~1s tick a burst of `P_TREND_BURST_SAMPLES` raw reads is averaged into one low-noise sample - same noise reduction a 10 Hz stream would give, taken as one burst per tick instead of spread out. Each burst sample goes into a `P_TREND_WINDOW_S`-second ring buffer.
- The floor delta is committed between two *confirmed-stationary* plateaus, never against in-transit samples, so cabin pressurization or door draughts mid-move can't pollute it.
- Fundamental problem: the pressure delta per floor is small relative to sensor noise (~30-35 Pa for a typical ~3m floor near sea level) and building HVAC/stack-effect pressurization biases pressure independent of altitude - P alone has a poor signal-to-noise ratio and no external "trip start/end" trigger, so noise/drift can accumulate into phantom floor counts over a long idle period.
- Tunables: `P_TREND_BURST_SAMPLES`, `P_TREND_WINDOW_S`, `P_TREND_LOOKBACK_TICKS`, `P_TREND_CONFIRM_TICKS`, `P_TREND_STEP_FRACTION`.

## 2. Pressure-Accelerometer Predictor (P_A)

**Idea:** use the accelerometer to tell *when* the cabin might be moving, then let the pressure trend confirm what actually happened. Door-independent - it must see every accel kick regardless of door state.

**State machine:** same `IDLE`/`MOVING` shape as P, but driven by *resolved kicks* instead of raw ticks. A kick doesn't resolve immediately - it only arms a decision. On the accel-threshold rising edge, a `P_A_TREND_DECISION_TICKS`-tick settle window starts (or restarts, if one was already pending); once it elapses, the altitude change since the kick is classified UP/DOWN/STAT (same threshold as P) and the table below applies:

| State | Resolved kick | -> State | Action |
|---|---|---|---|
| IDLE | STAT | IDLE | noise/vibration - refresh baseline |
| IDLE | UP / DOWN | MOVING | leg starts from the pre-kick baseline |
| MOVING | STAT | IDLE | braking kick settled - commit delta (leg start -> now) |
| MOVING | same direction | MOVING | noise mid-leg, ignored |
| MOVING | opposite direction | MOVING | reversal - commit delta (leg start -> kick point), restart leg from kick point |

**Details:**
- The reason a kick can't be trusted directly as "start"/"stop": a burst of `|accel_z|` above threshold looks the same whether the cabin is starting to accelerate or braking to a stop. Deciding only after the settle window - once pressure has had time to actually move if it's going to - avoids misreading every dip below threshold (including ones mid-leg at constant velocity) as "motion stopped."
- Reuses predictor P's per-tick altitude sample instead of taking its own reading, so both compare against the same `pressure_avg` stream.
- Known weaknesses: the IMU's gravity/bias offset needs per-device calibration (`gravity_error` is currently a rough hardcoded default); a single fixed threshold trades false positives (vibration, door slam) against false negatives (soft starts/stops).
- Tunables: `P_A_TREND_DECISION_TICKS` (own), `P_TREND_STEP_FRACTION` (shared with P); `ACCEL_THRESHOLD`/`ACCEL_THRESHOLD_COUNT` (imu_module.c, shape the underlying kick signal itself).

## 3. Pressure-Door-State Predictor (P_D)

**Idea:** assume the cabin only moves while the door is closed - bracket a pressure delta between a door-close and the next door-open.

**State machine:** two states, `WAITING` (no valid start snapshot) and `ARMED` (start captured).

| State | Event | -> State | Action |
|---|---|---|---|
| WAITING | DOOR_CLOSED | ARMED | capture start altitude |
| ARMED | DOOR_OPEN | WAITING | capture stop altitude, commit delta (start -> stop) |
| WAITING | DOOR_OPEN | WAITING | no valid start - log and ignore |

**Details:**
- Unconditionally trusts every door cycle as real movement - the only predictor that also accumulates `relative_altitude` (a running sum of every committed delta), since its bracketing gives it an unambiguous "movement happened here" window the others don't have.
- Weaknesses this creates: door state alone doesn't confirm the cabin actually moved (a held door, or a false close/open glitch, brackets a phantom trip out of nothing); a long dwell between close and open gives weather/temperature drift more time to accumulate and be misread as a real floor change. Predictor 4 exists specifically to address this.
- No tunables beyond the shared `FLOOR_HEIGHT`.

## 4. Combined Predictor (P_D_M)

**Idea:** P_D's door bracketing, but only trust it if the accelerometer actually saw the cabin move - directly fixes P_D's "door cycle with no confirmed movement" weakness.

**State machine:** three states, `IDLE`, `ARMED_WAITING_MOTION`, `ARMED_CONFIRMED`.

| State | Event | -> State | Action |
|---|---|---|---|
| IDLE / any | DOOR_CLOSED | ARMED_WAITING_MOTION | reset, arm |
| ARMED_WAITING_MOTION | accel kick active | ARMED_CONFIRMED | capture start altitude |
| ARMED_CONFIRMED | DOOR_OPEN | IDLE | capture stop altitude, commit delta (start -> stop) |
| ARMED_WAITING_MOTION | DOOR_OPEN | IDLE | never saw motion - drop silently, no trip |

**Details:**
- Unlike P_D, `DOOR_CLOSED` only arms the predictor - it does not snapshot a start altitude immediately. `ARMED_WAITING_MOTION` is polled every tick (not just on the `DOOR_CLOSED` tick) so a kick arriving any time later in the closed window is still caught.
- Reuses `g_accel_kick_active` (the same door-independent raw signal P_A drains) rather than `imu_module.c`'s door-gated `moving` field. `moving` is itself derived from the same door transitions this predictor already receives on its own door-state queue, so re-deriving "armed" locally avoids adding a second cross-module signal for state each module can compute independently.
- Does not attempt to resolve direction/magnitude from the accelerometer (that's P_A's job) - the kick is used purely as a boolean "did the cabin actually move" gate; the floor delta still comes entirely from pressure.
- Inherits every weakness of the underlying accel-kick detector (bias calibration, threshold tuning, debounce - see predictor 2), and now depends on door state, motion, and pressure all being correct together: a single missed or false reading from any one of them can drop a real trip or fabricate one.
- No tunables beyond the shared `FLOOR_HEIGHT`.
