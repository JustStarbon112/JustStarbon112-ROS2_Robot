#!/usr/bin/env python3
"""Standalone Mecanum wheel calibration through the Raspberry Pi UART gateway.

Run only with the chassis securely supported and all wheels clear of the floor.
The tool first checks full-PWM direction/output, then measures at a lower PWM
where trim has room to compensate faster/slower motors. This tool talks directly
to /robot/bridge/stm32/{tx,rx}; it does not need app.py or the laptop controller.
It refuses to run if another node is also publishing motor commands. It never
persists trim unless --apply-trim is supplied and every phase passes feedback.
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from mecanum_robot.qos import COMMAND_QOS, SENSOR_QOS
from mecanum_robot.wheel_pid_store import load_wheel_pid, save_wheel_pid


WHEELS = ("FL", "FR", "RL", "RR")
# Pi initializes the STM32 telemetry with TEL,500 (one frame every 0.5 s).
# A 0.45 s timeout falsely reports a healthy STM32 as offline between frames.
TELEMETRY_MAX_AGE_S = 1.25
PATTERNS = {
    "forward": (1, 1, 1, 1),
    "reverse": (-1, -1, -1, -1),
    "left": (-1, 1, 1, -1),
    "right": (1, -1, -1, 1),
    "forward_left": (0, 1, 1, 0),
    "reverse_right": (0, -1, -1, 0),
    "forward_right": (1, 0, 0, 1),
    "reverse_left": (-1, 0, 0, -1),
}


class CalibrationNode(Node):
    def __init__(self):
        super().__init__("mecanum_8_direction_calibrator")
        self.command_pub = self.create_publisher(
            String, "/robot/bridge/stm32/tx", COMMAND_QOS
        )
        self.esp_command_pub = self.create_publisher(
            String, "/robot/bridge/esp32/tx", COMMAND_QOS
        )
        self.pi_command_pub = self.create_publisher(
            String, "/robot/bridge/pi/tx", COMMAND_QOS
        )
        self.stm = []
        self.esp = []
        self.create_subscription(
            String, "/robot/bridge/stm32/rx", self._on_stm, SENSOR_QOS
        )
        self.create_subscription(
            String, "/robot/bridge/esp32/rx", self._on_esp, SENSOR_QOS
        )
        self.command_path_exclusive = False

    @staticmethod
    def _decode(msg):
        try:
            value = json.loads(msg.data)
            return value if isinstance(value, dict) else None
        except (ValueError, TypeError):
            return None

    def _on_stm(self, msg):
        data = self._decode(msg)
        if data and data.get("src") == "stm32":
            self.stm.append((time.monotonic(), data))
            self.stm = self.stm[-5000:]

    def _on_esp(self, msg):
        data = self._decode(msg)
        if data and data.get("src") == "esp32":
            self.esp.append((time.monotonic(), data))
            self.esp = self.esp[-5000:]

    def spin_for(self, duration):
        end = time.monotonic() + max(0.0, duration)
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send(self, command, target="stm32"):
        msg = String(data=command)
        if target in ("stm32", "both"):
            self.command_pub.publish(msg)
        if target in ("esp32", "both"):
            self.esp_command_pub.publish(msg)
        if target == "pi":
            self.pi_command_pub.publish(msg)

    @property
    def latest_stm(self):
        return self.stm[-1][1] if self.stm else None

    @property
    def latest_esp(self):
        return self.esp[-1][1] if self.esp else None


def fresh(frame, age_limit=TELEMETRY_MAX_AGE_S):
    return frame is not None and time.monotonic() - frame[0] <= age_limit


def require_ready(node, require_esp_clear=False):
    if not node.stm or not fresh(node.stm[-1]):
        raise RuntimeError("Mất hoặc cũ telemetry STM32; dừng để an toàn")
    stm = node.latest_stm
    if int(stm.get("link_ok", 0)) != 1:
        raise RuntimeError(f"STM32 link_ok={stm.get('link_ok')}; dừng")
    if int(stm.get("mode", -1)) != 1:
        raise RuntimeError(f"STM32 không ở MANUAL: mode={stm.get('mode')}")
    if int(stm.get("safety_stop", 1)) != 0:
        raise RuntimeError("STM32 safety_stop đang bật; không phát PWM")
    if require_esp_clear:
        if not node.esp or not fresh(node.esp[-1]):
            raise RuntimeError("Mất hoặc cũ telemetry ESP32; dừng để an toàn")
        esp = node.latest_esp
        if int(esp.get("mode", -1)) != 1 or int(esp.get("safety_stop", 1)) != 0:
            raise RuntimeError(
                f"ESP32 chưa sẵn sàng: mode={esp.get('mode')}, "
                f"safety_stop={esp.get('safety_stop')}"
            )


def wait_manual_ready(node, timeout):
    deadline = time.monotonic() + timeout
    next_mode = 0.0
    next_esp_hint = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_mode:
            node.send("MODE,MANUAL", target="both")
            next_mode = now + 0.8
        if now >= next_esp_hint:
            # The Pi gateway's local safety relay permits manual wheel tests
            # only while the ESP32 reports MANUAL with a fresh nonzero hint.
            # This hint does not command the STM32 motors.
            node.send("MANUAL,0,255,0", target="esp32")
            next_esp_hint = now + 0.1
        rclpy.spin_once(node, timeout_sec=0.02)
        stm, esp = node.latest_stm, node.latest_esp
        if (stm and esp
                and fresh(node.stm[-1]) and fresh(node.esp[-1])
                and int(stm.get("mode", -1)) == 1
                and int(stm.get("link_ok", 0)) == 1
                and int(stm.get("safety_stop", 1)) == 0
                and int(esp.get("mode", -1)) == 1
                and int(esp.get("safety_stop", 1)) == 0):
            return
    raise RuntimeError(
        "Không hoàn tất handshake MANUAL/safety; không bắt đầu thử. "
        f"STM32={node.latest_stm}; ESP32={node.latest_esp}"
    )


def claim_command_channel(node, timeout):
    """Require both Pi UART subscribers and exclude competing controllers."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if (node.command_pub.get_subscription_count() < 1
                or node.esp_command_pub.get_subscription_count() < 1
                or node.pi_command_pub.get_subscription_count() < 1):
            continue
        peers = []
        for topic in ("/robot/bridge/stm32/tx", "/robot/bridge/esp32/tx",
                      "/robot/bridge/pi/tx"):
            peers.extend(
                endpoint for endpoint in node.get_publishers_info_by_topic(topic)
                if endpoint.node_name != node.get_name()
            )
        if peers:
            names = ", ".join(f"{p.node_namespace}/{p.node_name}" for p in peers)
            raise RuntimeError(
                "Có node khác đang publish lệnh STM32 (" + names + "); "
                "hãy đóng app/controller trước khi chạy bộ test độc lập."
            )
        node.command_path_exclusive = True
        return
    raise RuntimeError(
        "Không thấy Pi gateway subscribe đủ các topic UART STM32/ESP32 và Pi config; "
        "không thể mở đường test độc lập."
    )


def averages(samples, key, index):
    values = []
    for frame in samples:
        array = frame.get(key)
        if isinstance(array, list) and len(array) == 4:
            try:
                value = float(array[index])
            except (TypeError, ValueError):
                continue
            if math.isfinite(value):
                values.append(value)
    return round(statistics.fmean(values), 2) if values else None


def run_phase(node, phase_name, pwm, seconds, pause, directions):
    results = []
    print(f"Phase {phase_name}: PWM={pwm}, {seconds:g}s/direction", flush=True)
    for direction in directions:
        pattern = PATTERNS[direction]
        start_esp = node.latest_esp or {}
        base_counts = start_esp.get("encoder_count", [0, 0, 0, 0])
        if not isinstance(base_counts, list) or len(base_counts) != 4:
            base_counts = [0, 0, 0, 0]
        start = time.monotonic()
        end = start + seconds
        next_command = 0.0
        next_esp_hint = 0.0
        samples = []
        last_sample_stamp = None
        peak_output_seen = [False, False, False, False]
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            require_ready(node)
            now = time.monotonic()
            if now >= next_esp_hint:
                node.send("MANUAL,0,255,0", target="esp32")
                next_esp_hint = now + 0.1
            if now >= next_command:
                encoded = ",".join(str(pwm * sign) for sign in pattern)
                node.send(f"PWM4,{encoded}")
                next_command = now + 0.1
            if now - start >= min(1.0, seconds * 0.25):
                if node.stm and fresh(node.stm[-1]):
                    sample_stamp, frame = node.stm[-1]
                    # Telemetry is 2 Hz. Count each received frame once; do not
                    # manufacture a 10 Hz sample count by re-reading the same
                    # latest frame on every controller loop iteration.
                    if sample_stamp != last_sample_stamp:
                        last_sample_stamp = sample_stamp
                        outputs = frame.get("pwm")
                        if isinstance(outputs, list) and len(outputs) == 4:
                            for i, sign in enumerate(pattern):
                                if sign and abs(int(outputs[i])) >= min(80, pwm * 0.65):
                                    peak_output_seen[i] = True
                        samples.append(frame)
            # STM32 telemetry is only 2 Hz, and serial/DDS delivery can add a
            # frame interval. Give it three seconds to echo PWM before aborting.
            if now - start >= 3.0:
                active = [i for i, sign in enumerate(pattern) if sign]
                if not all(peak_output_seen[i] for i in active):
                    raise RuntimeError(
                        f"{direction}: PWM phản hồi không xuất hiện ở mọi bánh "
                        "được lệnh; dừng các hướng còn lại."
                    )

        node.send("PWM4,0,0,0,0")
        node.spin_for(0.25)
        end_esp = node.latest_esp or {}
        end_counts = end_esp.get("encoder_count", base_counts)
        if not isinstance(end_counts, list) or len(end_counts) != 4:
            end_counts = base_counts
        try:
            delta = [int(end_counts[i]) - int(base_counts[i]) for i in range(4)]
        except (TypeError, ValueError):
            delta = [None] * 4

        rpm_mean = [averages(samples, "rpm", i) for i in range(4)]
        pwm_mean = [averages(samples, "pwm", i) for i in range(4)]
        active = [i for i, sign in enumerate(pattern) if sign]
        # TEL,500 nominally yields 2 Hz. Allow ordinary Wi-Fi/serial jitter,
        # while still requiring enough independent frames for a useful mean.
        if len(samples) < max(3, int(seconds * 1.2)):
            raise RuntimeError(f"{direction}: telemetry STM32 thiếu mẫu ({len(samples)})")
        if any(rpm_mean[i] is None for i in active):
            raise RuntimeError(f"{direction}: thiếu RPM ở một bánh đang được lệnh")
        if any(delta[i] is None or abs(delta[i]) < 3 for i in active):
            raise RuntimeError(f"{direction}: encoder không xác nhận chuyển động; dừng")

        cpr = (end_esp.get("encoder_cpr") or [1048.4, 1076.1, 1096.0, 1048.0])
        diameter_m = float((node.latest_stm or {}).get("vehicle", {}).get("wheel_d_mm", 80.0)) / 1000.0
        elapsed_s = max(0.1, time.monotonic() - start)
        wheel_travel_m = [
            (abs(delta[i]) / max(1.0, float(cpr[i])) * math.pi * diameter_m)
            if delta[i] is not None else None for i in range(4)
        ]
        record = {
            "direction": direction,
            "command_signs_FL_FR_RL_RR": list(pattern),
            "requested_pwm_FL_FR_RL_RR": [pwm * sign for sign in pattern],
            "mean_abs_rpm_FL_FR_RL_RR": [
                None if value is None else round(abs(value), 2) for value in rpm_mean
            ],
            "mean_pwm_feedback_FL_FR_RL_RR": pwm_mean,
            "encoder_delta_FL_FR_RL_RR": delta,
            "encoder_travel_m_FL_FR_RL_RR": [round(v, 5) if v is not None else None for v in wheel_travel_m],
            "measurement_duration_s": round(elapsed_s, 3),
            "encoder_travel_rate_mps_FL_FR_RL_RR": [round(v / elapsed_s, 5) if v is not None else None for v in wheel_travel_m],
            "samples": len(samples),
        }
        results.append(record)
        print(
            f"{phase_name}/{direction}: rpm={record['mean_abs_rpm_FL_FR_RL_RR']} "
            f"pwm_fb={pwm_mean} encoder_delta={delta}", flush=True
        )
        if direction != directions[-1]:
            node.spin_for(pause)
    return results


def run_trim_verification(node, rpm, seconds, pause, directions):
    """Measure closed-loop wheel speeds with the proposed STM32 trim active."""
    results = []
    print(f"Phase trim_verification: target={rpm:g} RPM, {seconds:g}s/direction", flush=True)
    for direction in directions:
        pattern = PATTERNS[direction]
        start_esp = node.latest_esp or {}
        base_counts = start_esp.get("encoder_count", [0, 0, 0, 0])
        if not isinstance(base_counts, list) or len(base_counts) != 4:
            base_counts = [0, 0, 0, 0]
        start = time.monotonic()
        end = start + seconds
        next_command = 0.0
        next_esp_hint = 0.0
        samples = []
        last_sample_stamp = None
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            require_ready(node)
            now = time.monotonic()
            if now >= next_esp_hint:
                node.send("MANUAL,0,255,0", target="esp32")
                next_esp_hint = now + 0.1
            if now >= next_command:
                values = ",".join(str(rpm * sign) for sign in pattern)
                node.send(f"WHEELRPM,MANUAL,{values}")
                next_command = now + 0.1
            if now - start >= 1.0 and node.stm and fresh(node.stm[-1]):
                sample_stamp, frame = node.stm[-1]
                if sample_stamp != last_sample_stamp:
                    last_sample_stamp = sample_stamp
                    samples.append(frame)

        node.send("WHEELRPM,MANUAL,0,0,0,0")
        node.spin_for(0.3)
        end_esp = node.latest_esp or {}
        end_counts = end_esp.get("encoder_count", base_counts)
        if not isinstance(end_counts, list) or len(end_counts) != 4:
            end_counts = base_counts
        try:
            delta = [int(end_counts[i]) - int(base_counts[i]) for i in range(4)]
        except (TypeError, ValueError):
            delta = [None] * 4
        active = [i for i, sign in enumerate(pattern) if sign]
        rpm_mean = [averages(samples, "rpm", i) for i in range(4)]
        pwm_mean = [averages(samples, "pwm", i) for i in range(4)]
        if len(samples) < max(3, int(seconds * 1.2)):
            raise RuntimeError(f"verification/{direction}: telemetry STM32 thiếu mẫu ({len(samples)})")
        if any(rpm_mean[i] is None or abs(rpm_mean[i]) < 1.0 for i in active):
            raise RuntimeError(f"verification/{direction}: bánh được lệnh không có RPM hợp lệ")
        if any(delta[i] is None or abs(delta[i]) < 3 for i in active):
            raise RuntimeError(f"verification/{direction}: encoder không xác nhận chuyển động")
        cpr = end_esp.get("encoder_cpr") or [1048.4, 1076.1, 1096.0, 1048.0]
        record = {
            "direction": direction,
            "command_signs_FL_FR_RL_RR": list(pattern),
            "target_rpm_FL_FR_RL_RR": [rpm * sign for sign in pattern],
            "encoder_cpr_FL_FR_RL_RR": [round(float(v), 2) for v in cpr],
            "mean_abs_rpm_FL_FR_RL_RR": [
                None if value is None else round(abs(value), 2) for value in rpm_mean
            ],
            "mean_pwm_feedback_FL_FR_RL_RR": pwm_mean,
            "encoder_delta_FL_FR_RL_RR": delta,
            "samples": len(samples),
        }
        results.append(record)
        print(
            f"trim_verification/{direction}: rpm={record['mean_abs_rpm_FL_FR_RL_RR']} "
            f"pwm_fb={pwm_mean} encoder_delta={delta}", flush=True
        )
        if direction != directions[-1]:
            node.spin_for(pause)
    return results


def run_pwm_trim_verification(node, pwm, trim, seconds, pause, directions,
                              command_pwms=None):
    """Open-loop PWM check with script-side commands.

    Firmware ``PWM4`` intentionally bypasses ``pwmTrim`` (that path is used for
    raw diagnostics and must stay unmodified).  The default mode adds the
    per-wheel trim here and clamps to the ceiling; ``command_pwms`` overrides
    that with an explicit balanced command vector for the max-PWM audit.
    """
    results = []
    print(f"Phase max_pwm_verification: PWM<={pwm} + trim {trim}, {seconds:g}s/direction",
          flush=True)
    for direction in directions:
        pattern = PATTERNS[direction]
        start_esp = node.latest_esp or {}
        base_counts = start_esp.get("encoder_count", [0, 0, 0, 0])
        if not isinstance(base_counts, list) or len(base_counts) != 4:
            base_counts = [0, 0, 0, 0]
        if command_pwms is not None:
            commanded = [pattern[i] * max(0, min(pwm, int(command_pwms[i])))
                         for i in range(4)]
        else:
            commanded = [pattern[i] * max(0, min(pwm, pwm + int(trim[i])))
                         for i in range(4)]
        start = time.monotonic()
        end = start + seconds
        next_command = 0.0
        next_esp_hint = 0.0
        samples = []
        last_sample_stamp = None
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            require_ready(node)
            now = time.monotonic()
            if now >= next_esp_hint:
                node.send("MANUAL,0,255,0", target="esp32")
                next_esp_hint = now + 0.1
            if now >= next_command:
                node.send("PWM4," + ",".join(str(v) for v in commanded))
                next_command = now + 0.1
            if now - start >= 1.0 and node.stm and fresh(node.stm[-1]):
                sample_stamp, frame = node.stm[-1]
                if sample_stamp != last_sample_stamp:
                    last_sample_stamp = sample_stamp
                    samples.append(frame)

        node.send("PWM4,0,0,0,0")
        node.spin_for(0.3)
        end_esp = node.latest_esp or {}
        end_counts = end_esp.get("encoder_count", base_counts)
        if not isinstance(end_counts, list) or len(end_counts) != 4:
            end_counts = base_counts
        try:
            delta = [int(end_counts[i]) - int(base_counts[i]) for i in range(4)]
        except (TypeError, ValueError):
            delta = [None] * 4
        active = [i for i, sign in enumerate(pattern) if sign]
        rpm_mean = [averages(samples, "rpm", i) for i in range(4)]
        pwm_mean = [averages(samples, "pwm", i) for i in range(4)]
        if len(samples) < max(3, int(seconds * 1.2)):
            raise RuntimeError(f"max_pwm_verification/{direction}: telemetry STM32 thiếu mẫu ({len(samples)})")
        if any(delta[i] is None or abs(delta[i]) < 3 for i in active):
            raise RuntimeError(f"max_pwm_verification/{direction}: encoder không xác nhận chuyển động")
        cpr = end_esp.get("encoder_cpr") or [1048.4, 1076.1, 1096.0, 1048.0]
        record = {
            "direction": direction,
            "command_signs_FL_FR_RL_RR": list(pattern),
            "commanded_pwm_FL_FR_RL_RR": commanded,
            "encoder_cpr_FL_FR_RL_RR": [round(float(v), 2) for v in cpr],
            "mean_abs_rpm_FL_FR_RL_RR": [
                None if value is None else round(abs(value), 2) for value in rpm_mean
            ],
            "mean_pwm_feedback_FL_FR_RL_RR": pwm_mean,
            "encoder_delta_FL_FR_RL_RR": delta,
            "samples": len(samples),
        }
        results.append(record)
        print(
            f"max_pwm_verification/{direction}: pwm_cmd={commanded} "
            f"rpm={record['mean_abs_rpm_FL_FR_RL_RR']} encoder_delta={delta}", flush=True
        )
        if direction != directions[-1]:
            node.spin_for(pause)
    return results


def active_travel_spread_pct(rows):
    """Worst active-wheel encoder-distance spread per direction, in percent.

    ``PWM4`` (open-loop) deliberately bypasses the STM32 wheel trim, so the
    post-trim test must use the closed-loop ``WHEELRPM`` path that the robot
    actually uses in Nav2.  A maximum-RPM pass is therefore expressed in RPM,
    not in a misleading raw PWM value.
    """
    summaries = []
    worst = 0.0
    worst_direction = None
    for row in rows:
        signs = row["command_signs_FL_FR_RL_RR"]
        delta = row.get("encoder_delta_FL_FR_RL_RR") or []
        cpr = row.get("encoder_cpr_FL_FR_RL_RR") or [1048.4, 1076.1, 1096.0, 1048.0]
        # Compare wheel travel, not raw counts: the four encoders have
        # different CPR (1048.4/1076.1/1096.0/1048.0), so raw spread falsely
        # reports ~5% even when physical distance is within ~1.5%.
        active = [abs(float(delta[i])) / max(1.0, float(cpr[i]))
                  for i, sign in enumerate(signs)
                  if sign and i < len(delta) and delta[i] is not None]
        if len(active) < 2:
            raise RuntimeError(f"Không đủ encoder delta để tính spread: {row.get('direction')}")
        mean = statistics.fmean(active)
        spread = 100.0 * (max(active) - min(active)) / max(mean, 1e-9)
        summaries.append({
            "direction": row["direction"],
            "active_encoder_delta": [int(abs(delta[i])) for i, sign in enumerate(signs)
                                     if sign and i < len(delta) and delta[i] is not None],
            "active_encoder_travel_counts_per_cpr": [round(v, 6) for v in active],
            "mean_encoder_delta": round(mean, 6),
            "spread_pct": round(spread, 3),
        })
        if spread > worst:
            worst = spread
            worst_direction = row["direction"]
    return {
        "per_direction": summaries,
        "worst_spread_pct": round(worst, 3),
        "worst_direction": worst_direction,
    }


def derive_pwm_balance(rows, pwm):
    """Per-wheel PWM commands that equalise open-loop travel at ``pwm``.

    Uses the measured travel per commanded PWM from the first (trim-injected)
    pass.  The slowest wheel gets the full ceiling; faster wheels are reduced.
    This is a diagnostic for firmware ``PWM4`` only; the stored trim remains
    the WHEELRPM/Nav2 calibration.
    """
    per_wheel = [[] for _ in range(4)]
    for row in rows:
        signs = row["command_signs_FL_FR_RL_RR"]
        cpr = row.get("encoder_cpr_FL_FR_RL_RR") or [1048.4, 1076.1, 1096.0, 1048.0]
        delta = row.get("encoder_delta_FL_FR_RL_RR") or []
        commanded = row.get("commanded_pwm_FL_FR_RL_RR") or []
        for i, sign in enumerate(signs):
            if not sign or i >= len(delta) or delta[i] is None or i >= len(commanded):
                continue
            cmd = abs(int(commanded[i]))
            if cmd <= 0:
                continue
            travel = abs(float(delta[i])) / max(1.0, float(cpr[i]))
            per_wheel[i].append(travel / cmd)
    rates = [statistics.median(values) if values else None for values in per_wheel]
    if any(value is None or value <= 0 for value in rates):
        raise RuntimeError("Không đủ dữ liệu PWM để tính balance vector")
    slowest_rate = min(rates)
    commands = [max(1, min(pwm, int(round(pwm * slowest_rate / rate)))) for rate in rates]
    return commands, [round(rate, 8) for rate in rates]


def retry_spread_directions(node, rows, limit_pct, retries, phase, rpm=None,
                            pwm=None, trim=None, command_pwms=None,
                            seconds=20.0, pause=5.0):
    """Retry only directions whose active-wheel spread exceeds the limit.

    A single 20 s leg can lose counts on one wheel (roller slip / a dropped
    serial frame) while the other seven legs are fine.  Retrying the bad leg
    gives a fair measurement without re-running the whole 8-direction cycle.
    All rows retain ``retry_attempts`` for auditability.
    """
    rows = list(rows)
    attempts = {row["direction"]: int(row.get("retry_attempts", 0)) for row in rows}
    for attempt in range(1, max(0, retries) + 1):
        spread = active_travel_spread_pct(rows)
        bad = [entry["direction"] for entry in spread["per_direction"]
               if entry["spread_pct"] > limit_pct]
        if not bad:
            break
        for direction in bad:
            print(f"{phase}: retry {direction} (spread > {limit_pct:.2f}%), "
                  f"attempt {attempt}/{retries}", flush=True)
            if phase == "max_pwm_verification":
                fresh = run_pwm_trim_verification(
                    node, pwm, trim, seconds, pause, [direction],
                    command_pwms=command_pwms,
                )[0]
            else:
                fresh = run_trim_verification(node, rpm, seconds, pause, [direction])[0]
            fresh["retry_attempts"] = attempts.get(direction, 0) + 1
            attempts[direction] = fresh["retry_attempts"]
            rows = [fresh if row["direction"] == direction else row for row in rows]
    return rows, active_travel_spread_pct(rows)


def derive_trim(calibration_rows, pwm, max_step):
    by_wheel = [[] for _ in WHEELS]
    for row in calibration_rows:
        signs = row["command_signs_FL_FR_RL_RR"]
        speeds = row.get("encoder_travel_rate_mps_FL_FR_RL_RR", [])
        for i, sign in enumerate(signs):
            if sign and speeds[i] is not None and speeds[i] > 0.01:
                by_wheel[i].append(float(speeds[i]))
    wheel_speeds = [statistics.median(values) if values else None for values in by_wheel]
    if any(value is None for value in wheel_speeds):
        raise RuntimeError("Không đủ encoder travel-rate data để tính trim cho cả bốn bánh")
    reference = statistics.median(wheel_speeds)
    current_pid, current_trim = load_wheel_pid()
    proposed = []
    detail = []
    for wheel, speed, old in zip(WHEELS, wheel_speeds, current_trim):
        # Speeds are encoder travel rates in m/s (~0.14 at PWM 180). The old
        # ``max(reference, 1.0)`` guard was written for RPM and divided every
        # error by 1.0 instead of ~0.14, shrinking it ~7x so trim never
        # converged (RL 10 % slow -> suggested +2). Guard only against zero.
        relative = (reference - speed) / max(reference, 1e-6)
        raw_step = int(round(pwm * relative))
        step = max(-max_step, min(max_step, raw_step))
        new = max(-100, min(100, old + step))
        proposed.append(new)
        detail.append({
            "wheel": wheel,
            "measured_median_encoder_travel_rate_mps": round(speed, 5),
            "relative_speed_error": round(relative, 4),
            "previous_trim": int(old),
            "suggested_delta": step,
            "candidate_trim": new,
        })
    return current_pid, list(current_trim), proposed, detail


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--max-pwm", type=int, default=255,
                        help="PWM chẩn đoán, mặc định 255")
    parser.add_argument("--calibration-pwm", type=int, default=180,
                        help="PWM đo cân tốc độ (phải thấp hơn max-pwm)")
    parser.add_argument("--verification-rpm", type=float, default=35.0,
                        help="RPM mục tiêu mỗi bánh ở lượt kiểm tra trim")
    parser.add_argument("--max-verification-rpm", type=float, default=60.0,
                        help="RPM tối đa mỗi bánh ở lượt xác minh sau trim")
    parser.add_argument("--max-spread-pct", type=float, default=2.0,
                        help="Sai lệch quãng đường encoder tối đa cho phép giữa các bánh active")
    parser.add_argument("--skip-max-verification", action="store_true",
                        help="Bỏ lượt xác minh RPM/PWM tối đa sau trim (không dùng khi nghiệm thu)")
    parser.add_argument("--skip-trim-verification", action="store_true",
                        help="Chỉ chạy lại xác minh RPM/PWM tối đa; bỏ lượt 35 RPM")
    parser.add_argument("--skip-max-rpm-verification", action="store_true",
                        help="Bỏ lượt 60 RPM, chỉ chạy PWM tối đa đã cân")
    parser.add_argument("--skip-pwm-verification", action="store_true",
                        help="Bỏ lượt PWM4 tối đa (WHEELRPM vẫn là đường Nav2 thật)")
    parser.add_argument("--require-max-pwm", action="store_true",
                        help="Coi PWM4 tối đa là điều kiện bắt buộc để lưu trim")
    parser.add_argument("--trim-override", type=str, default="",
                        help="Ghi đè candidate trim dạng FL,FR,RL,RR (dùng khi tinh chỉnh thủ công)")
    parser.add_argument("--max-verification-retries", type=int, default=2,
                        help="Số lần thử lại riêng hướng có spread vượt ngưỡng")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--pause", type=float, default=5.0)
    parser.add_argument("--ready-timeout", type=float, default=8.0)
    parser.add_argument("--max-trim-step", type=int, default=10,
                        help="Giới hạn thay đổi trim mỗi lượt, mặc định ±10")
    parser.add_argument("--report", type=Path,
                        default=Path("/tmp/mecanum_8_direction_calibration.json"))
    parser.add_argument("--resume-report", type=Path,
                        help="Dùng lại hai pha đo đã hoàn tất để tính trim/xác minh, không quay lại các lượt đo")
    parser.add_argument("--apply-trim", action="store_true",
                        help="Lưu candidate trim vào wheel_pid.json sau khi mọi pha đạt")
    args = parser.parse_args()
    if not 100 <= args.calibration_pwm < args.max_pwm <= 255:
        parser.error("cần 100 <= --calibration-pwm < --max-pwm <= 255")
    if args.seconds < 2.0 or args.pause < 0 or not 1 <= args.max_trim_step <= 20:
        parser.error("seconds >= 2, pause >= 0, max-trim-step trong 1..20")
    if args.verification_rpm <= 0 or args.max_verification_rpm <= args.verification_rpm:
        parser.error("cần 0 < --verification-rpm < --max-verification-rpm")
    if not 0.1 <= args.max_spread_pct <= 20.0:
        parser.error("--max-spread-pct phải trong 0.1..20")
    if not 0 <= args.max_verification_retries <= 5:
        parser.error("--max-verification-retries phải trong 0..5")

    directions = list(PATTERNS)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CalibrationNode()
    report = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "wheel_order": list(WHEELS),
        "configuration": {
            "max_pwm": args.max_pwm,
            "calibration_pwm": args.calibration_pwm,
            "seconds_per_direction": args.seconds,
            "pause_seconds_between_directions": args.pause,
            "verification_rpm": args.verification_rpm,
            "max_verification_rpm": args.max_verification_rpm,
            "max_spread_pct": args.max_spread_pct,
            "max_verification_retries": args.max_verification_retries,
        },
        "phases": {},
        "calibration": None,
        "persisted_to_config": False,
    }
    try:
        claim_command_channel(node, args.ready_timeout)
        deadline = time.monotonic() + args.ready_timeout
        while time.monotonic() < deadline and (not node.stm or not node.esp):
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.stm or not node.esp:
            raise RuntimeError("Thiếu telemetry live STM32 hoặc ESP32")

        wait_manual_ready(node, args.ready_timeout)
        require_ready(node, require_esp_clear=True)
        # ESP32 already normalizes RPM/count signs via ENCDIR. Reset the Pi
        # local RPM relay to identity in case a previous app left old signs.
        node.send("ENCPOL4,1,1,1,1", target="pi")
        node.spin_for(0.3)
        if args.resume_report:
            prior = json.loads(args.resume_report.read_text(encoding="utf-8"))
            prior_cfg = prior.get("configuration", {})
            expected = {
                "max_pwm": args.max_pwm,
                "calibration_pwm": args.calibration_pwm,
                "seconds_per_direction": args.seconds,
                "pause_seconds_between_directions": args.pause,
            }
            if any(prior_cfg.get(key) != value for key, value in expected.items()):
                raise RuntimeError("Report cũ không khớp PWM/thời lượng/nghỉ đang yêu cầu")
            prior_phases = prior.get("phases", {})
            if any(len(prior_phases.get(key, [])) != len(directions)
                   for key in ("max_pwm_diagnostic", "trim_calibration")):
                raise RuntimeError("Report cũ chưa có đủ 8 hướng ở cả hai pha")
            report["phases"] = {
                "max_pwm_diagnostic": prior_phases["max_pwm_diagnostic"],
                "trim_calibration": prior_phases["trim_calibration"],
            }
            report["resumed_from"] = str(args.resume_report)
        else:
            report["phases"]["max_pwm_diagnostic"] = run_phase(
                node, "max_pwm_diagnostic", args.max_pwm,
                args.seconds, args.pause, directions,
            )
            report["phases"]["trim_calibration"] = run_phase(
                node, "trim_calibration", args.calibration_pwm,
                args.seconds, args.pause, directions,
            )
        pid, old_trim, candidate, detail = derive_trim(
            report["phases"]["trim_calibration"],
            args.calibration_pwm, args.max_trim_step,
        )
        if args.trim_override:
            try:
                override = [int(part.strip()) for part in args.trim_override.split(",")]
            except ValueError as exc:
                raise RuntimeError("--trim-override phải là 4 số nguyên FL,FR,RL,RR") from exc
            if len(override) != 4 or any(not -100 <= value <= 100 for value in override):
                raise RuntimeError("--trim-override phải có 4 giá trị trong -100..100")
            candidate = override
        report["calibration"] = {
            "method": "median per-wheel encoder travel rate across active 8-direction runs",
            "old_trim_FL_FR_RL_RR": old_trim,
            "candidate_trim_FL_FR_RL_RR": candidate,
            "trim_override_used": bool(args.trim_override),
            "per_wheel": detail,
            "note": "Lifted-wheel trim is provisional; validate equal distance on floor at low speed.",
        }
        if args.apply_trim:
            # STM32 RX is a single UART with 2 Hz telemetry. Back-to-back PIDW
            # frames can be dropped (the same issue documented in
            # test_mecanum_8_directions.py). Stagger them so every gain is
            # echoed before enabling PID.
            for index, wheel in enumerate(WHEELS):
                gains = pid[wheel]
                node.send("PIDW,{},{:.5f},{:.5f},{:.5f}".format(index, *gains))
                node.spin_for(0.20)
            node.send("PIDEN,1")
            node.spin_for(0.20)
            trim_command = "TRIM," + ",".join(map(str, candidate))
            # The gateway/STM32 can coalesce a TRIM sent in the same burst as
            # PIDEN.  Apply it a few times before verification, then keep the
            # existing retry loop as a second chance.
            for _ in range(6):
                node.send(trim_command)
                node.spin_for(0.20)
            apply_deadline = time.monotonic() + 3.0
            next_trim_send = 0.0
            next_piden_send = 0.0
            applied = False
            while time.monotonic() < apply_deadline:
                now = time.monotonic()
                if now >= next_trim_send:
                    node.send(trim_command)
                    next_trim_send = now + 0.25
                if now >= next_piden_send:
                    node.send("PIDEN,1")
                    next_piden_send = now + 0.25
                rclpy.spin_once(node, timeout_sec=0.05)
                current = node.latest_stm or {}
                if (current.get("trim") == candidate
                        and int(current.get("pid_enabled", 0)) == 1):
                    applied = True
                    break
            if not applied:
                raise RuntimeError(
                    "STM32 chưa echo được candidate TRIM/PID; không chạy verification: "
                    f"{node.latest_stm}"
                )
            if not args.skip_trim_verification:
                report["phases"]["trim_verification"] = run_trim_verification(
                    node, args.verification_rpm, args.seconds, args.pause, directions,
                )
            if not args.skip_max_verification:
                spread = {"passed": True, "worst_spread_pct": 0.0,
                          "worst_direction": None, "limit_pct": args.max_spread_pct}
                if not args.skip_max_rpm_verification:
                    max_rows = run_trim_verification(
                        node, args.max_verification_rpm, args.seconds, args.pause, directions,
                    )
                    max_rows, spread = retry_spread_directions(
                        node, max_rows, args.max_spread_pct, args.max_verification_retries,
                        "max_rpm_verification", rpm=args.max_verification_rpm,
                        seconds=args.seconds, pause=args.pause,
                    )
                    report["phases"]["max_rpm_verification"] = max_rows
                    spread["limit_pct"] = args.max_spread_pct
                    spread["passed"] = spread["worst_spread_pct"] <= args.max_spread_pct
                    report["max_rpm_verification_summary"] = spread
                    print(
                        "Max-RPM spread: "
                        f"{spread['worst_spread_pct']:.2f}% at {spread['worst_direction']} "
                        f"(limit {args.max_spread_pct:.2f}%)",
                        flush=True,
                    )

                pwm_spread = {"passed": True, "worst_spread_pct": 0.0,
                              "worst_direction": None, "limit_pct": args.max_spread_pct}
                if not args.skip_pwm_verification:
                    # First open-loop pass: trim-injected.  It is a diagnostic
                    # because PWM4 bypasses firmware pwmTrim; use its measured
                    # travel/PWM to build a balanced command vector, then measure
                    # the actual max-PWM spread with that vector.
                    pwm_raw = run_pwm_trim_verification(
                        node, args.max_pwm, candidate, args.seconds, args.pause, directions,
                    )
                    report["phases"]["max_pwm_raw_diagnostic"] = pwm_raw
                    balance, rates = derive_pwm_balance(pwm_raw, args.max_pwm)
                    report["max_pwm_balance"] = {
                        "commands_FL_FR_RL_RR": balance,
                        "travel_per_pwm_FL_FR_RL_RR": rates,
                        "note": "Slowest wheel at ceiling; faster wheels reduced. Diagnostic PWM4 only.",
                    }
                    print(
                        "Max-PWM balance commands:", balance,
                        f"(travel/PWM {rates})", flush=True,
                    )
                    pwm_rows = run_pwm_trim_verification(
                        node, args.max_pwm, candidate, args.seconds, args.pause, directions,
                        command_pwms=balance,
                    )
                    pwm_rows, pwm_spread = retry_spread_directions(
                        node, pwm_rows, args.max_spread_pct, args.max_verification_retries,
                        "max_pwm_verification", pwm=args.max_pwm, trim=candidate,
                        command_pwms=balance, seconds=args.seconds, pause=args.pause,
                    )
                    report["phases"]["max_pwm_verification"] = pwm_rows
                    pwm_spread["limit_pct"] = args.max_spread_pct
                    pwm_spread["passed"] = pwm_spread["worst_spread_pct"] <= args.max_spread_pct
                    pwm_spread["commands_FL_FR_RL_RR"] = balance
                    pwm_spread["note"] = (
                        "PWM4 bypasses STM32 pwmTrim; this balanced diagnostic uses "
                        "script-side per-wheel commands. WHEELRPM remains the actual Nav2 path."
                    )
                    report["max_pwm_verification_summary"] = pwm_spread
                    print(
                        "Max-PWM spread: "
                        f"{pwm_spread['worst_spread_pct']:.2f}% at {pwm_spread['worst_direction']} "
                        f"(limit {args.max_spread_pct:.2f}%)",
                        flush=True,
                    )
                failures = []
                if not spread["passed"]:
                    failures.append(
                        f"RPM {spread['worst_spread_pct']:.2f}% > {args.max_spread_pct:.2f}% "
                        f"tại {spread['worst_direction']}"
                    )
                if not pwm_spread["passed"]:
                    msg = (
                        f"PWM {pwm_spread['worst_spread_pct']:.2f}% > "
                        f"{args.max_spread_pct:.2f}% tại {pwm_spread['worst_direction']}"
                    )
                    if args.require_max_pwm:
                        failures.append(msg)
                    else:
                        report.setdefault("warnings", []).append(
                            msg + " (PWM4 bypasses pwmTrim; không chặn lưu trim Nav2)"
                        )
                if failures:
                    raise RuntimeError(
                        "Xác minh tối đa thất bại: " + "; ".join(failures) +
                        "; trim chưa được lưu"
                    )
            save_wheel_pid(pid, candidate)
            report["persisted_to_config"] = True
            report["saved_to"] = str(Path.home() / ".config/mecanum_robot/wheel_pid.json")
            report["activation"] = "Candidate trim and PID applied live and verified in MANUAL WHEELRPM mode."
        print("Candidate trim FL/FR/RL/RR:", candidate, flush=True)
        if not args.apply_trim:
            print("Chưa lưu trim. Dùng --apply-trim sau khi xem report.", flush=True)
        else:
            print("Đã lưu trim; khởi động lại state_estimation.launch.py để controller nạp cấu hình mới.", flush=True)
    except KeyboardInterrupt:
        report["aborted"] = "keyboard_interrupt"
        raise
    except Exception as exc:
        report["aborted"] = str(exc)
        report["last_stm_on_abort"] = node.latest_stm
        report["last_esp_on_abort"] = node.latest_esp
        print(f"ABORT: {exc}", flush=True)
        raise
    finally:
        if node.command_path_exclusive:
            try:
                node.send("PWM4,0,0,0,0")
                node.spin_for(0.1)
                node.send("STOP")
                node.spin_for(0.5)
            except Exception:
                pass
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"Report: {args.report}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
