# 8-direction low-speed verification — 20/35 RPM

Date: 2026-12-05  
Robot state: lifted wheels, app/controller stopped, Pi gateway running.  
Trim under test: `FL/FR/RL/RR = [10, -20, 15, -10]`  
PID: `[0.5, 2.0, 0.0]` on all wheels.

---

## 1. Result summary

### 35 RPM — PASS

```text
worst spread: 1.967% at left
limit:        2.000%
report:       scripts/8dir_verify_35rpm.json
```

Per-direction spread:

```text
forward       1.567%
reverse       1.014%
left          1.967%
right         0.724%
forward_left  1.895%
reverse_right 1.965%
forward_right 0.830%
reverse_left  1.328%
```

### 20 RPM — FAIL with the current static trim

```text
worst spread: 12.221% at left
limit:        2.000%
report:       scripts/8dir_verify_20rpm.json
```

Tuning attempts (not saved; current trim unchanged):

| Trim candidate | Worst spread | Worst direction | Report |
|---|---:|---|---|
| `[10,-20,15,-10]` | **12.221%** | left | `8dir_verify_20rpm.json` |
| `[9,-17,14,-9]` | **4.398%** | right | `8dir_verify_20rpm_tune1.json` |
| `[9,-13,14,-9]` | **3.700%** | forward_left | `8dir_verify_20rpm_tune2.json` |
| `[8,-8,14,-9]` | **5.770%** | right | `8dir_verify_20rpm_tune3.json` |

The two tuning attempts improved the result substantially but did not reach the 2%
acceptance threshold.

---

## 2. Interpretation

At 35 RPM the current calibration is valid for Nav2.  
At 20 RPM the same static trim is not sufficient.

Likely contributors:

1. **Low-speed breakaway/friction variation** between wheels.
2. Firmware applies trim proportionally:
   ```c
   trimScale = abs(value) / 100
   ```
   At 20 RPM the base PWM is around 85, so the trim is only about 85% effective.
3. A single static trim cannot be optimal for both 20 RPM and 60 RPM.
4. Lifted-wheel testing can differ from loaded floor behaviour.

---

## 3. Conclusion for Nav2

- Nav2 at **35 RPM** is supported by the current calibration.
- Nav2 at **20 RPM** is **not verified** against the 2% wheel-distance criterion.
- Current saved trim remains:
  ```text
  FL/FR/RL/RR = [10, -20, 15, -10]
  ```
- No unsuccessful tuning candidate was saved.

---

## 4. Next options

### Option A — Keep current calibration and avoid 20 RPM

Use a Nav2 minimum wheel speed around **24–35 RPM** (`nav_min_wheel_rpm`), where
the current trim is verified.

### Option B — Add speed-dependent trim

The controller would select a trim table based on target wheel speed, e.g.:

```text
20 RPM:  [9, -13, 14, -9]
35 RPM:  [10, -20, 15, -10]
60 RPM:  [10, -20, 15, -10]
```

This needs careful ramp/hysteresis because changing STM32 trim during motion can
cause a transient. It is a code change and must be tested on the floor.

### Option C — Recalibrate at 20 RPM on the floor

Lifted-wheel results are provisional. If 20 RPM is required in real navigation,
measure with the robot on the floor and loaded before choosing a final trim.
