#!/usr/bin/env python3
"""Eight-direction mecanum wheel test with encoder anomaly detection.

Drives the robot through the eight holonomic directions (forward, reverse,
left, right and the four diagonals) with one direct ``WHEELRPM`` command per
direction, records STM32 + ESP32 telemetry and verifies, per wheel:

  * the rotation SIGN matches the mecanum convention (polarity evidence),
  * ACTIVE wheels reach their commanded speed and stay stable,
  * IDLE wheels (the two coupled wheels of a diagonal) stay still - any
    encoder movement there is flagged as noise/coupling anomaly.

The convention table is cross-checked against ``kinematics.body_to_wheel_mps``
at startup (no hand-asserted signs), telemetry is filtered with the same
median-3 + first-order LPF math the ESP32 firmware uses
(``firmware/ESP32_IO_BRIDGE_V4/encoder_filter.h``, cutoff 3 Hz), and results
are printed as a table plus saved as JSON for calibration support.

Run inside the Raspberry Pi gateway container (same flow as
``calibrate_wheel_trim.py``; the script supplies its own HB heartbeat and
RPM4 relay so it works with the laptop app closed or in STOP mode):

    docker cp scripts/test_mecanum_8_directions.py \
        mecanum_hardware_gateway:/tmp/test_mecanum_8_directions.py
    docker exec mecanum_hardware_gateway bash -c \
        'source /opt/ros/humble/setup.bash && source /robot_ws/install/setup.bash \
         && python3 /tmp/test_mecanum_8_directions.py --probe-floor'

Each direction runs for ``--seconds`` (default 10 s) at ``--rpm`` (default:
the STM32-reported max, 60 RPM) so a leg covers ~2.5 m; directions are
arranged in opposite pairs so the net displacement stays near zero.  You need
~2.5 m of clear floor around the robot.  ``--probe-floor`` adds four short
strafe probes below/above the firmware MIN_DRIVE_PWM boundary plus a
diagonal-residual probe to document the open-loop floor behaviour with
encoder data.

No direction is ever flipped and no parameter is written by this script: it
only measures and reports (polarity/trim suggestions are report-only).
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from mecanum_robot.kinematics import body_to_wheel_mps
from mecanum_robot.qos import COMMAND_QOS, SENSOR_QOS

WHEELS = ("FL", "FR", "RL", "RR")

# Encoder signs matching the live ENCPOL4=[1,1,1,1] config: after the
# motor-polarity fix every wheel's raw counts already run with the
# robot-forward convention (the earlier [-1,1,-1,1] belonged to the old
# motor_polarity and made the verdict flag FL/RL as mismatches).
# Report-only here - re-derive from the report's polarity_verdict if a
# wheel is ever rewired.
ENCODER_POLARITY = [1, 1, 1, 1]

# Measured x1 encoder counts per output-wheel revolution from robot.yaml,
# ordered FL/FR/RL/RR. Keep the per-wheel values for accurate diagnostics.
ENCODER_CPR = (1048.4, 1076.1, 1096.0, 1048.0)

# Desired gains come from the live wheel_pid.json — the same file
# laptop_controller pushes — so reset_pid() always re-applies exactly what
# the robot runs (kp/ki/kd edit in one place only).
try:
    from mecanum_robot.wheel_pid_store import load_wheel_pid, wheel_pid_path

    WHEEL_PID, _ = load_wheel_pid(wheel_pid_path())
except Exception:
    WHEEL_PID = {
        "FL": [1.0, 0.1, 0.3], "FR": [1.0, 0.1, 0.3],
        "RL": [1.0, 0.1, 0.3], "RR": [1.0, 0.1, 0.3],
    }

# Mecanum convention: + = wheel rolls the robot-forward direction (ROS body
# frame, +y left).  Cross-checked against kinematics at startup.
DIRECTIONS = {
    "forward": (1, 1, 1, 1),
    "reverse": (-1, -1, -1, -1),
    "left": (-1, 1, 1, -1),
    "right": (1, -1, -1, 1),
    "forward_left": (0, 1, 1, 0),
    "forward_right": (1, 0, 0, 1),
    "reverse_left": (-1, 0, 0, -1),
    "reverse_right": (0, -1, -1, 0),
    # Quay tại chỗ (2026-11-20): chỉ chạy khi gọi rõ --directions rotate_left,rotate_right.
    "rotate_left": (-1, 1, -1, 1),
    "rotate_right": (1, -1, 1, -1),
}

# Canonical body twists (vx, vy, wz) used for the kinematics cross-check.
CANONICAL_TWIST = {
    "forward": (1.0, 0.0, 0.0),
    "reverse": (-1.0, 0.0, 0.0),
    "left": (0.0, 1.0, 0.0),
    "right": (0.0, -1.0, 0.0),
    "forward_left": (1.0, 1.0, 0.0),
    "forward_right": (1.0, -1.0, 0.0),
    "reverse_left": (-1.0, 1.0, 0.0),
    "reverse_right": (-1.0, -1.0, 0.0),
    "rotate_left": (0.0, 0.0, 1.0),
    "rotate_right": (0.0, 0.0, -1.0),
}

# Opposite legs pair up so the robot ends near where it started.
RUN_ORDER = (
    "forward",
    "reverse",
    "left",
    "right",
    "forward_left",
    "reverse_right",
    "forward_right",
    "reverse_left",
)

# Vehicle geometry only matters for wz (zero in every canonical twist), but
# pass the real values anyway so the check reflects the shipped parameters.
WHEELBASE_M = 0.237958
TRACK_WIDTH_M = 0.209557


# --------------------------------------------------------------------------- #
# Convention check (pure math, no ROS)
# --------------------------------------------------------------------------- #
def verify_convention():
    """Compare DIRECTIONS against body_to_wheel_mps sign patterns."""
    mismatches = []
    derived = {}
    for name, twist in CANONICAL_TWIST.items():
        vx, vy, wz = twist
        wheels = body_to_wheel_mps(vx, vy, wz, WHEELBASE_M, TRACK_WIDTH_M)
        pattern = tuple(0 if abs(v) < 1e-9 else (1 if v > 0 else -1) for v in wheels)
        derived[name] = pattern
        if pattern != DIRECTIONS[name]:
            mismatches.append(
                f"{name}: kinematics={pattern} table={DIRECTIONS[name]}"
            )
    return mismatches, derived


# --------------------------------------------------------------------------- #
# Project-style filters (mirror the ESP32 firmware math)
# --------------------------------------------------------------------------- #
def median3_filter(values):
    """Sliding 3-point median (same family as the ESP32 median3)."""
    out = []
    for index in range(len(values)):
        window = values[max(0, index - 1) : index + 2]
        out.append(statistics.median(window))
    return out


def encoder_lpf_alpha(dt_seconds, cutoff_hz):
    """Exact copy of encoder_filter.h encoderLpfAlpha()."""
    if dt_seconds <= 0.0 or cutoff_hz <= 0.0:
        return 0.0
    return 1.0 - math.exp(-6.28318530718 * cutoff_hz * dt_seconds)


def filter_series(samples, cutoff_hz):
    """median-3 then first-order LPF over [(t, value), ...] samples."""
    values = [value for _, value in samples]
    if len(values) < 3:
        return list(values)
    medianed = median3_filter(values)
    if len(samples) >= 2 and samples[-1][0] > samples[0][0]:
        dt = (samples[-1][0] - samples[0][0]) / (len(samples) - 1)
    else:
        dt = 0.05
    alpha = encoder_lpf_alpha(dt, cutoff_hz)
    if alpha <= 0.0:
        alpha = 0.1
    out = []
    acc = medianed[0]
    for value in medianed:
        acc += alpha * (value - acc)
        out.append(acc)
    return out


# --------------------------------------------------------------------------- #
# ROS bridge IO (same structure as calibrate_wheel_trim.py)
# --------------------------------------------------------------------------- #
class BridgeIO(Node):
    def __init__(self):
        super().__init__("eight_dir_test")
        self.frames = []
        self.esp_frames = []
        self.tx_log = []
        # Transient stop tracking: any mode/safety/link transition (the
        # STM32 zeroes targetRPM inside stopRobot(), so a single interlock
        # pulse kills a single-shot command until it is re-sent).
        self.stop_events = []
        self._last_state = None
        self.create_subscription(String, "/robot/bridge/stm32/rx", self._rx, SENSOR_QOS)
        self.create_subscription(String, "/robot/bridge/esp32/rx", self._esp_rx, SENSOR_QOS)
        self.stm_pub = self.create_publisher(String, "/robot/bridge/stm32/tx", COMMAND_QOS)
        self.esp_pub = self.create_publisher(String, "/robot/bridge/esp32/tx", COMMAND_QOS)

    @property
    def pub(self):
        return self.stm_pub

    def _esp_rx(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get("src") != "esp32":
            return
        data["_t"] = time.monotonic()
        self.esp_frames.append(data)
        # RPM4 feedback is relayed locally by hardware_bridge
        # (relay_rpm_feedback, with an EMA low-pass for encoder noise).  This
        # script used to relay it too, but that double-relay raced the bridge
        # and bypassed the filter — so we only record frames for measurement.

    def _rx(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get("src") == "stm32" and isinstance(data.get("rpm"), list) and len(data["rpm"]) == 4:
            data["_t"] = time.monotonic()
            self.frames.append(data)
            state = (
                int(data.get("mode", -1)),
                int(data.get("safety_stop", -1)),
                int(data.get("link_ok", -1)),
            )
            if state != self._last_state:
                self.stop_events.append(
                    {"t": round(data["_t"], 3), "mode": state[0],
                     "safety_stop": state[1], "link_ok": state[2]}
                )
                self._last_state = state

    def send(self, line, target="stm32"):
        self.tx_log.append(f"[{target}] {line}")
        if target in ("stm32", "both"):
            self.stm_pub.publish(String(data=line))
        if target in ("esp32", "both"):
            self.esp_pub.publish(String(data=line))
        # Keep the STM32 watchdog fed during the settle wait too: a single
        # >300 ms HB gap calls stopRobot() which zeroes targetRPM.
        end = time.monotonic() + 0.20
        next_hb = time.monotonic()
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if now >= next_hb:
                self.pub.publish(String(data="HB"))
                next_hb = now + 0.10

    def reset_pid(self):
        """Clear the STM32 PID integral before a measured run.

        Braking with target 0 keeps the firmware loop active, so the
        integral winds negative during every spin-down and would carry a
        stale offset into the next direction.  One PIDW per wheel resets it
        (gains + integral + previousError); the 0.12 s spacing avoids the
        STM32 RX-buffer drop that rapid back-to-back PIDW frames hit.  Runs
        only between directions — never mid-measurement, where a reset
        would inject a derivative kick and oscillate the speed loop.
        """
        for _w in ("FL", "FR", "RL", "RR"):
            kp, ki, kd = WHEEL_PID.get(_w, (1.0, 0.1, 0.3))
            self.pub.publish(
                String(data="PIDW,%s,%.5f,%.5f,%.5f" % (_w, float(kp), float(ki), float(kd)))
            )
            self.pump(0.12)

    def pump(self, seconds, hb=True, resend=None):
        # STM32 watchdog stops the drive 300 ms after the last gateway
        # command - keep the link alive ourselves while collecting.  A
        # transient interlock pulse zeroes targetRPM in the firmware, so
        # while moving, re-send the wheel command periodically (this mirrors
        # what laptop_controller does continuously at teleop rate).
        end = time.monotonic() + seconds
        next_hb = time.monotonic()
        next_resend = time.monotonic()
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if hb and now >= next_hb:
                self.pub.publish(String(data="HB"))
                next_hb = now + 0.10
            if resend and now >= next_resend:
                self.pub.publish(String(data=resend))
                next_resend = now + 0.25


# --------------------------------------------------------------------------- #
# Analysis
# --------------------------------------------------------------------------- #
def _valid_frames(frames, key):
    out = []
    for frame in frames:
        values = frame.get(key)
        if isinstance(values, list) and len(values) == 4:
            try:
                parsed = [float(v) for v in values]
            except (TypeError, ValueError):
                continue
            if all(math.isfinite(v) for v in parsed):
                out.append((frame, parsed))
    return out


def analyze_direction(name, target, stm_window, esp_window, args, duration_s, max_rpm,
                      stop_events=None):
    result = {
        "name": name,
        "target_rpm": [round(v, 2) for v in target],
        "duration_s": round(duration_s, 2),
        "n_stm_frames": len(stm_window),
        "n_esp_frames": len(esp_window),
        "wheels": {},
        "anomalies": [],
    }
    events = list(stop_events or [])
    result["n_stop_events"] = len(events)
    result["stop_events"] = events
    if len(events) > args.stop_event_max:
        result["anomalies"].append(
            f"{len(events)} transient stop events during window (mode/safety/link "
            f"flaps: {events[:6]}) - check the ESP32 interlock / Pi safety relay"
        )

    # Firmware target echo: a mismatch means another node is fighting us
    # (e.g. the laptop app still in MANUAL sending its own commands).
    echoes = set()
    for frame in stm_window:
        echo = frame.get("target_rpm")
        if isinstance(echo, list) and len(echo) == 4:
            try:
                echoes.add(tuple(round(float(v) + 0.0, 1) for v in echo))
            except (TypeError, ValueError):
                pass
    wanted = tuple(round(float(v) + 0.0, 1) for v in target)
    result["target_rpm_echo"] = [list(e) for e in sorted(echoes)]
    if echoes and wanted not in echoes:
        result["anomalies"].append(
            f"conflicting target_rpm echo {sorted(echoes)} != commanded {list(wanted)} "
            "(another publisher - close app.py or set it to STOP?)"
        )
    for key in ("mode", "safety_stop", "link_ok", "pid_enabled", "control_kind"):
        values = sorted({int(frame.get(key, -1)) for frame in stm_window})
        result[f"window_{key}"] = values
        if key in ("safety_stop", "link_ok") and values and values != [0 if key == "safety_stop" else 1]:
            result["anomalies"].append(f"window_{key}={values} (expected [{0 if key == 'safety_stop' else 1}])")

    stm_parsed = _valid_frames(stm_window, "rpm")
    stm_pwm = _valid_frames(stm_window, "pwm")
    esp_parsed = _valid_frames(esp_window, "rpm")
    window_span = duration_s
    if len(stm_window) >= 2:
        window_span = stm_window[-1]["_t"] - stm_window[0]["_t"]

    esp_counts = [f.get("encoder_count") for f in esp_window]
    esp_glitch = [f.get("encoder_glitch_rejected") for f in esp_window]

    if not stm_parsed:
        result["anomalies"].append("no STM32 rpm samples in window (RPM4 relay dead?)")
    if not esp_parsed:
        result["anomalies"].append("no ESP32 frames in window (encoder stream dead?)")

    for index, wheel in enumerate(WHEELS):
        tgt = float(target[index])
        samples = [(frame["_t"], values[index]) for frame, values in stm_parsed]
        filtered = filter_series(samples, args.lpf_hz)
        mean = statistics.fmean(filtered) if filtered else 0.0
        stdev = statistics.stdev(filtered) if len(filtered) > 1 else 0.0
        raw_values = [values[index] for _, values in esp_parsed]
        raw_mean = statistics.fmean(raw_values) if raw_values else 0.0

        counts = [c[index] for c in esp_counts if isinstance(c, list) and len(c) == 4]
        glitches = [g[index] for g in esp_glitch if isinstance(g, list) and len(g) == 4]
        enc_delta = (counts[-1] - counts[0]) if len(counts) >= 2 else 0
        glitch_delta = (glitches[-1] - glitches[0]) if len(glitches) >= 2 else 0
        pwm_mean = (
            statistics.fmean(v[index] for _, v in stm_pwm) if stm_pwm else None
        )
        expected_counts = abs(tgt) * window_span * ENCODER_CPR[index] / 60.0

        wheel_report = {
            "target_rpm": round(tgt, 2),
            "rpm_mean": round(mean, 2),
            "rpm_stdev": round(stdev, 2),
            "rpm_samples": len(filtered),
            "esp_raw_mean": round(raw_mean, 2),
            "pwm_mean": None if pwm_mean is None else round(pwm_mean, 1),
            "encoder_delta": enc_delta,
            "expected_counts": round(expected_counts, 0),
            "glitch_delta": glitch_delta,
        }

        if abs(tgt) < 1e-6:
            creep = abs(mean) > args.idle_max_rpm
            rolled = abs(enc_delta) > args.idle_count_max
            wheel_report["status"] = "IDLE-ANOMALY" if (creep or rolled) else "IDLE-OK"
            if creep:
                result["anomalies"].append(
                    f"{wheel}: IDLE but encoder rpm {mean:+.1f} (limit {args.idle_max_rpm}) - "
                    "coupled wheels must not spin"
                )
            if rolled:
                result["anomalies"].append(
                    f"{wheel}: IDLE but encoder moved {enc_delta:+d} counts "
                    f"(limit +/-{args.idle_count_max})"
                )
            if glitch_delta > args.glitch_max:
                result["anomalies"].append(
                    f"{wheel}: {glitch_delta} encoder glitches rejected during window"
                )
        else:
            sign_ok = mean * tgt > 0.0
            mag_ok = abs(mean) >= args.active_min_ratio * abs(tgt)
            stable = stdev <= args.stdev_max
            wheel_report["sign_ok"] = sign_ok
            wheel_report["magnitude_ok"] = mag_ok
            wheel_report["stable"] = stable
            # Polarity evidence from the RAW encoder (target vs raw sign).
            if abs(raw_mean) > max(2.0, args.idle_max_rpm):
                wheel_report["polarity_vote"] = 1 if raw_mean * tgt > 0 else -1
            wheel_report["status"] = "OK" if (sign_ok and mag_ok and stable) else "FAIL"
            if not sign_ok:
                result["anomalies"].append(
                    f"{wheel}: wrong rotation - commanded {tgt:+.1f} rpm but measured "
                    f"{mean:+.1f} rpm (check motor/encoder polarity)"
                )
            if not mag_ok:
                result["anomalies"].append(
                    f"{wheel}: under-speed - commanded {tgt:+.1f} rpm, measured "
                    f"{mean:+.1f} rpm (< {args.active_min_ratio * 100:.0f}%)"
                )
            if not stable:
                result["anomalies"].append(
                    f"{wheel}: unstable - rpm stdev {stdev:.1f} > {args.stdev_max} "
                    "(rough/noisy tracking)"
                )
            if glitch_delta > args.glitch_max:
                result["anomalies"].append(
                    f"{wheel}: {glitch_delta} encoder glitches rejected during window"
                )

        result["wheels"][wheel] = wheel_report
    return result


def relative_errors_for_trim(results, current_trim=None):
    """WheelTrimLearner math over the four all-active directions."""
    per_wheel = [[] for _ in WHEELS]
    for result in results:
        target = result["target_rpm"]
        if any(abs(t) < 1e-6 for t in target):
            continue
        if len({abs(round(t, 1)) for t in target}) != 1:
            continue  # common-magnitude only
        errs = []
        for index, wheel in enumerate(WHEELS):
            tgt = target[index]
            direction = 1.0 if tgt >= 0.0 else -1.0
            measured = result["wheels"][wheel]["rpm_mean"]
            errs.append(direction * (measured - tgt) / max(abs(tgt), 1.0))
        mean_err = sum(errs) / 4.0
        for index, err in enumerate(errs):
            per_wheel[index].append(err - mean_err)
    if not any(per_wheel):
        return None
    rel = [
        statistics.fmean(values) if values else 0.0 for values in per_wheel
    ]
    gain = 120.0  # same conservative open-loop dRPM/dPWM guess as calibrate
    deltas = [max(-40, min(40, int(round(-v * gain)))) for v in rel]
    current = list(current_trim or [0, 0, 0, 0])
    suggested = [max(-100, min(100, c + d)) for c, d in zip(current, deltas)]
    return {
        "relative_error": [round(v, 4) for v in rel],
        "trim_current": current,
        "trim_delta": deltas,
        "trim_suggested": suggested,
        "note": "report-only; apply via TRIM,<fl>,<fr>,<rl>,<rr> after review",
    }


def polarity_verdict(results):
    verdict = {}
    for index, wheel in enumerate(WHEELS):
        agree = disagree = 0
        for result in results:
            vote = result["wheels"][wheel].get("polarity_vote")
            if vote is None:
                continue
            if vote == ENCODER_POLARITY[index]:
                agree += 1
            else:
                disagree += 1
        verdict[wheel] = {
            "assumed": ENCODER_POLARITY[index],
            "votes_for": agree,
            "votes_against": disagree,
            "consistent": disagree == 0 and agree > 0,
        }
    return verdict


# --------------------------------------------------------------------------- #
# Reporting
# --------------------------------------------------------------------------- #
def print_report(results, verdict, trim, anomalies):
    print("=" * 78)
    print("EIGHT-DIRECTION MECANUM TEST - per-wheel telemetry (filtered rpm)")
    print("=" * 78)
    for result in results:
        print(f"\n--- {result['name']}  target={result['target_rpm']}  "
              f"frames stm={result['n_stm_frames']} esp={result['n_esp_frames']}")
        if result.get("n_stop_events"):
            print(f"  transient stop events: {result['n_stop_events']} {result['stop_events']}")
        for wheel in WHEELS:
            data = result["wheels"][wheel]
            print(
                "  {:<3} tgt {:+7.1f}  rpm {:+7.1f} +/-{:<5.1f}  raw {:+7.1f}  "
                "pwm {:>6}  encΔ {:+7d} (exp {:>6.0f})  glΔ {:<3} {}".format(
                    wheel,
                    data["target_rpm"],
                    data["rpm_mean"],
                    data["rpm_stdev"],
                    data["esp_raw_mean"],
                    "-" if data["pwm_mean"] is None else f"{data['pwm_mean']:.0f}",
                    data["encoder_delta"],
                    data["expected_counts"],
                    data["glitch_delta"],
                    data["status"],
                )
            )
    print("\n" + "=" * 78)
    print("POLARITY VERDICT (raw encoder vs commanded sign; report-only)")
    for wheel, data in verdict.items():
        state = "CONSISTENT" if data["consistent"] else "MISMATCH"
        print(f"  {wheel}: assumed {data['assumed']:+d}  "
              f"for={data['votes_for']} against={data['votes_against']}  {state}")
    if trim:
        print("\nTRIM suggestion (report-only): rel_err="
              + str(trim["relative_error"])
              + f"  current={trim['trim_current']}"
              + "  ->  TRIM," + ",".join(str(v) for v in trim["trim_suggested"]))
    print("\nANOMALIES: " + (str(len(anomalies)) if anomalies else "0"))
    for line in anomalies:
        print("  ! " + line)


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #
def build_probes(max_rpm, residual_rpm):
    """Floor-behaviour probes: strafe magnitudes below/above MIN_DRIVE_PWM and
    a diagonal with the small residual pair real teleop corner pushes produce."""
    probes = []
    strafe_left = DIRECTIONS["left"]
    strafe_right = DIRECTIONS["right"]
    for step, magnitude in enumerate((10.0, 15.0, 20.0, 30.0)):
        signs = strafe_left if step % 2 == 0 else strafe_right
        direction = "left" if step % 2 == 0 else "right"
        name = f"probe_strafe_{direction}_{magnitude:.0f}rpm"
        probes.append((name, [magnitude * s for s in signs]))
    diagonal = DIRECTIONS["forward_left"]  # active FL/RR; FR/RL idle in pure 45°
    probes.append(
        (
            # Teleop corner push leaves a small positive residual on the idle
            # pair (0.22/0.16 scales -> ~9.5 RPM after normalization); the
            # floor probe shows what the firmware does with it.
            "probe_diag_residual",
            [residual_rpm if abs(s) == 0 else max_rpm * s for s in diagonal],
        )
    )
    return probes


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rpm", type=float, default=None,
                    help="per-wheel |RPM| (default: STM32 vehicle.max_rpm, usually 60)")
    ap.add_argument("--seconds", type=float, default=10.0, help="motion duration per direction")
    ap.add_argument("--settle", type=float, default=1.0, help="transient discard window")
    ap.add_argument("--pause", type=float, default=1.5, help="stopped pause between directions")
    ap.add_argument("--directions", type=str, default=None,
                    help="comma list to run a subset (order follows RUN_ORDER)")
    ap.add_argument("--probe-floor", action="store_true",
                    help="after the 8 directions run strafe/residual floor probes")
    ap.add_argument("--probe-seconds", type=float, default=3.0)
    ap.add_argument("--residual-rpm", type=float, default=9.5,
                    help="diagonal residual pair (default 9.5 = teleop 0.22/0.16 corner)")
    ap.add_argument("--lpf-hz", type=float, default=3.0,
                    help="analysis LPF cutoff (firmware uses 3.0 Hz)")
    ap.add_argument("--active-min-ratio", type=float, default=0.50,
                    help="active wheel must reach this fraction of commanded |rpm|")
    ap.add_argument("--stdev-max", type=float, default=8.0, help="max filtered rpm stdev")
    ap.add_argument("--idle-max-rpm", type=float, default=6.0,
                    help="max |rpm| allowed on an idle (zero-command) wheel")
    ap.add_argument("--idle-count-max", type=int, default=50,
                    help="max |encoder counts| an idle wheel may roll")
    ap.add_argument("--glitch-max", type=int, default=50,
                    help="max encoder glitch rejections per window")
    ap.add_argument("--stop-event-max", type=int, default=3,
                    help="max transient mode/safety/link flaps per window before flagging")
    ap.add_argument("--report", type=str,
                    default=str(Path(__file__).resolve().with_name("8dir_report_latest.json")),
                    help="where to write the JSON report")
    ap.add_argument("--pid", action="store_true",
                    help="2026-11-20: bật PID bánh (PIDEN,1) — đo như khi lái thật (vòng kín)")
    ap.add_argument("--gains", type=str, default=None,
                    help="kp,ki,kd cho cả 4 bánh (vd. 0.5,2.0,0 từ wheel_pid.json trên laptop) — container không có file này")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the convention check + planned commands, do not move")
    args = ap.parse_args()

    mismatches, derived = verify_convention()
    print("Kinematics convention check (body_to_wheel_mps vs prompt table):")
    for name in DIRECTIONS:
        state = "OK" if derived[name] == DIRECTIONS[name] else "MISMATCH"
        print(f"  {name:<15} table={DIRECTIONS[name]} kin={derived[name]} {state}")
    if mismatches:
        print("CONVENTION MISMATCH - refusing to run:")
        for line in mismatches:
            print("  ! " + line)
        return 2

    wanted = (
        [d.strip() for d in args.directions.split(",") if d.strip()]
        if args.directions
        else list(RUN_ORDER)
    )
    unknown = [d for d in wanted if d not in DIRECTIONS]
    if unknown:
        print(f"Unknown directions: {unknown}")
        return 2
    run_list = [d for d in RUN_ORDER if d in wanted] + [d for d in wanted if d not in RUN_ORDER]

    if args.dry_run:
        print("\nDry run - planned commands (no motion):")
        for name in run_list:
            signs = DIRECTIONS[name]
            print(f"  {name:<15} WHEELRPM,MANUAL,{','.join(str(s) for s in signs)} x rpm  "
                  f"for {args.seconds}s  (active: "
                  f"{[WHEELS[i] for i, s in enumerate(signs) if s]})")
        if args.probe_floor:
            print("  + floor probes (strafe 10/15/20/30 rpm, diagonal residual "
                  f"{args.residual_rpm} rpm)")
        print(f"\nTravel estimate: {args.seconds}s x max RPM -> ~{0.2513 * args.seconds:.1f} m "
              "per leg; opposite legs are paired so net displacement ~ 0.")
        return 0

    rclpy.init()
    node = BridgeIO()
    report = {
        "meta": {
            "args": vars(args),
            "kinematics_check": "match",
            "run_order": run_list,
            "encoder_polarity_assumed": ENCODER_POLARITY,
        },
        "directions": {},
        "probes": {},
    }
    results = []
    exit_code = 0
    try:
        # Wait until BOTH bridge subscriptions match so the first commands
        # cannot be dropped by DDS discovery timing.
        deadline = time.monotonic() + 5.0
        while (node.stm_pub.get_subscription_count() == 0
               or node.esp_pub.get_subscription_count() == 0) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        report["meta"]["tx_matched"] = (
            node.stm_pub.get_subscription_count() > 0
            and node.esp_pub.get_subscription_count() > 0
        )
        if not report["meta"]["tx_matched"]:
            print("Bridge topics not discovered - is the Pi gateway container up?")
            return 1

        node.pump(0.5)
        idle = node.frames[-1] if node.frames else None
        report["meta"]["idle_state"] = None if idle is None else {
            "mode": idle.get("mode"),
            "safety_stop": idle.get("safety_stop"),
            "pid_enabled": idle.get("pid_enabled"),
            "trim": idle.get("trim"),
        }
        max_rpm = args.rpm
        if max_rpm is None:
            max_rpm = float((idle or {}).get("vehicle", {}).get("max_rpm") or 60.0)
        report["meta"]["max_rpm"] = max_rpm

        # MODE,MANUAL must reach BOTH chips or the Pi interlock keeps
        # re-asserting SAFETY,1 (see calibrate_wheel_trim.py).
        node.send("MODE,MANUAL", target="both")
        ready_by = time.monotonic() + 3.0
        safety_clear = False
        while time.monotonic() < ready_by:
            node.pump(0.2)
            frame = node.frames[-1] if node.frames else None
            if frame and int(frame.get("safety_stop", 1)) == 0 and int(frame.get("mode", -1)) == 1:
                safety_clear = True
                break
        report["meta"]["safety_clear"] = safety_clear
        if not safety_clear:
            print("STM32 safety interlock did not clear within 3 s - aborting.")
            return 1
        if args.gains:
            kp, ki, kd = (float(v) for v in args.gains.split(","))
            for _w in ("FL", "FR", "RL", "RR"):
                WHEEL_PID[_w] = (kp, ki, kd)
        if args.pid:
            node.reset_pid()
            node.send("PIDEN,1")
            node.pump(0.3)
            report["meta"]["pid_forced"] = True
        if idle is not None and int(idle.get("pid_enabled", 0)) == 1:
            print("WARNING: pid_enabled=1 (closed loop) - floor probes will not "
                  "reflect open-loop behaviour.")
            report["meta"]["pid_warning"] = True

        print(f"\nRunning {len(run_list)} directions at {max_rpm:.0f} RPM x "
              f"{args.seconds:.0f}s (settle {args.settle:.1f}s, pause {args.pause:.1f}s)...")
        try:
            for name in run_list:
                signs = DIRECTIONS[name]
                target = [max_rpm * s for s in signs]
                node.reset_pid()
                cmd = "WHEELRPM,MANUAL," + ",".join(f"{v:.1f}" for v in target)
                t0 = time.monotonic()
                node.send(cmd)
                node.pump(args.seconds, resend=cmd)
                t1 = time.monotonic()
                node.send("WHEELRPM,MANUAL,0.0,0.0,0.0,0.0")
                node.pump(args.pause)
                stm_window = [f for f in node.frames if t0 + args.settle <= f["_t"] <= t1]
                esp_window = [f for f in node.esp_frames if t0 + args.settle <= f["_t"] <= t1]
                events = [e for e in node.stop_events if t0 <= e["t"] <= t1
                          and (e["mode"] != 1 or e["safety_stop"] != 0 or e["link_ok"] != 1)]
                result = analyze_direction(
                    name, target, stm_window, esp_window, args, t1 - t0, max_rpm,
                    stop_events=events,
                )
                results.append(result)
                report["directions"][name] = result
                print(f"  {name:<15} done "
                      f"({'anomaly' if result['anomalies'] else 'ok'}, "
                      f"{len(events)} stop-events)")

            if args.probe_floor:
                print("Running floor probes...")
                for name, target in build_probes(max_rpm, args.residual_rpm):
                    node.reset_pid()
                    cmd = "WHEELRPM,MANUAL," + ",".join(f"{v:.1f}" for v in target)
                    t0 = time.monotonic()
                    node.send(cmd)
                    node.pump(args.probe_seconds, resend=cmd)
                    t1 = time.monotonic()
                    node.send("WHEELRPM,MANUAL,0.0,0.0,0.0,0.0")
                    node.pump(args.pause)
                    stm_window = [
                        f for f in node.frames if t0 + args.settle <= f["_t"] <= t1
                    ]
                    esp_window = [
                        f for f in node.esp_frames if t0 + args.settle <= f["_t"] <= t1
                    ]
                    events = [e for e in node.stop_events if t0 <= e["t"] <= t1
                              and (e["mode"] != 1 or e["safety_stop"] != 0 or e["link_ok"] != 1)]
                    result = analyze_direction(
                        name, target, stm_window, esp_window, args,
                        t1 - t0, max_rpm, stop_events=events,
                    )
                    results.append(result)
                    report["probes"][name] = result
                    print(f"  {name:<26} done "
                          f"({'anomaly' if result['anomalies'] else 'ok'}, "
                          f"{len(events)} stop-events)")
        finally:
            node.send("STOP", target="both")
            node.pump(0.5)

        verdict = polarity_verdict(results)
        current_trim = list((report["meta"].get("idle_state") or {}).get("trim") or [0, 0, 0, 0])
        trim = relative_errors_for_trim(
            [r for r in results if not r["name"].startswith("probe_")], current_trim
        )
        anomalies = [
            f"{r['name']}: {line}" for r in results for line in r["anomalies"]
        ]
        report["polarity_verdict"] = verdict
        report["trim_suggestion"] = trim
        report["anomalies"] = anomalies
        report["n_anomalies"] = len(anomalies)
        report["stop_events_all"] = list(node.stop_events)
        report["tx"] = list(node.tx_log)

        print_report(results, verdict, trim, anomalies)
        Path(args.report).write_text(json.dumps(report, indent=2))
        print(f"\nReport written: {args.report}")
        print(json.dumps({k: report[k] for k in
                          ("polarity_verdict", "trim_suggestion", "n_anomalies")}, indent=2))
        exit_code = 1 if anomalies else 0
    finally:
        try:
            node.send("STOP", target="both")
            node.pump(0.3)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
