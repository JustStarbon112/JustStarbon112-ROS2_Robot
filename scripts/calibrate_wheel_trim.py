#!/usr/bin/env python3
"""Per-wheel open-loop trim calibration for the Mecanum STM32 gateway.

Drives the STM32 (through the Pi hardware-bridge topics) with a
*common-magnitude in-place rotation* - the robot spins about its own centre
so it never travels, while every wheel still sees ground load.  Telemetry is
recorded, the direction-normalized per-wheel tracking error is computed with
the same math as ``WheelTrimLearner`` (drive_correction.py), and a suggested
``TRIM`` line is printed.

Run it inside the Raspberry Pi gateway container (the bridge topics live
there, and the script supplies its own HB heartbeat + RPM4 relay so it works
even when the laptop app is closed):

    docker cp scripts/calibrate_wheel_trim.py \
        mecanum_hardware_gateway:/tmp/calibrate_wheel_trim.py
    docker exec mecanum_hardware_gateway bash -c \
        'source /opt/ros/humble/setup.bash && source /robot_ws/install/setup.bash \
         && python3 /tmp/calibrate_wheel_trim.py'                  # measure
    docker exec mecanum_hardware_gateway bash -c \
        'source /opt/ros/humble/setup.bash && source /robot_ws/install/setup.bash \
         && python3 /tmp/calibrate_wheel_trim.py --trim=-1,-6,4,2' # push + measure

Iterate until |relative_error| is inside +/-5% (the WheelTrimLearner
deadband), then store the winning values in
``~/.config/mecanum_robot/wheel_trim.json`` ({"wheel_trim": [fl, fr, rl, rr]})
so the laptop controller re-pushes them at startup.

Notes:
  * MODE,MANUAL / STOP go to BOTH chips: the Pi's safety interlock reads the
    ESP32 mode and keeps re-asserting SAFETY,1 otherwise.
  * ENCODER_POLARITY below matches this robot's wiring (FL/RL raw counts run
    opposite to the robot-forward convention).  If a wheel is rewired,
    re-derive it as sign(target*measured) per wheel - compare the report's
    esp_rpm_mean (raw) against target_rpm.
"""

import argparse
import json
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from mecanum_robot.qos import COMMAND_QOS, SENSOR_QOS

WHEELS = ("FL", "FR", "RL", "RR")

# Encoder signs learned from a first common-magnitude run: with targets
# [-40,+40,-40,+40] every raw ESP32 count moved positive, so FL/RL report the
# opposite sign of the robot-forward convention.  Same convention as
# WheelTrimLearner's candidate = sign(target*measured) in laptop_controller.
ENCODER_POLARITY = [-1, 1, -1, 1]


class BridgeIO(Node):
    def __init__(self):
        super().__init__("rr_calib")
        self.frames = []
        self.esp_frames = []
        self.tx_log = []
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
        # Local RPM4 relay: the container image predates hardware_bridge's
        # pi_local relay, so feed the STM32 wheel-speed telemetry ourselves
        # (the app's laptop_controller does the same when it runs).
        rpm = data.get("rpm")
        if isinstance(rpm, list) and len(rpm) == 4:
            try:
                values = [float(v) * s for v, s in zip(rpm, ENCODER_POLARITY)]
            except (TypeError, ValueError):
                return
            if all(v == v and abs(v) != float("inf") for v in values):
                self.stm_pub.publish(
                    String(data="RPM4," + ",".join(f"{v:.2f}" for v in values))
                )

    def _rx(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get("src") == "stm32" and isinstance(data.get("rpm"), list) and len(data["rpm"]) == 4:
            data["_t"] = time.monotonic()
            self.frames.append(data)

    def send(self, line, target="stm32"):
        self.tx_log.append(f"[{target}] {line}")
        if target in ("stm32", "both"):
            self.stm_pub.publish(String(data=line))
        if target in ("esp32", "both"):
            self.esp_pub.publish(String(data=line))
        end = time.monotonic() + 0.20
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def pump(self, seconds):
        # The STM32 watchdog stops the drive 300 ms after the last gateway
        # command (laptop_controller sends HB every 100 ms while the app is
        # up) - keep the link alive ourselves during the measurement.
        end = time.monotonic() + seconds
        next_hb = time.monotonic()
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_hb:
                self.pub.publish(String(data="HB"))
                next_hb = now + 0.10


def mean_per_wheel(frames, key):
    return [statistics.fmean(float(f[key][i]) for f in frames) for i in range(4)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rpm", type=float, default=40.0, help="common |RPM| per wheel")
    ap.add_argument("--seconds", type=float, default=4.0, help="motion duration")
    ap.add_argument("--settle", type=float, default=1.2, help="transient discard")
    ap.add_argument("--trim", type=str, default=None,
                    help="a,b,c,d pushed before the run (use --trim=-1,-6,4,2 form)")
    ap.add_argument("--keep", action="store_true", help="do not send STOP at the end")
    args = ap.parse_args()

    rclpy.init()
    node = BridgeIO()
    report = {"tx": [], "n_frames": 0}
    try:
        # Wait until BOTH bridge subscriptions are matched so the first
        # commands cannot be dropped by DDS discovery timing.
        match_deadline = time.monotonic() + 5.0
        while (node.stm_pub.get_subscription_count() == 0
               or node.esp_pub.get_subscription_count() == 0) and time.monotonic() < match_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        report["tx_matched"] = (
            node.stm_pub.get_subscription_count() > 0
            and node.esp_pub.get_subscription_count() > 0
        )
        node.pump(0.5)
        idle = node.frames[-1] if node.frames else None
        report["idle"] = None if idle is None else {
            "mode": idle.get("mode"), "safety_stop": idle.get("safety_stop"),
            "trim": idle.get("trim"), "rpm": idle.get("rpm"),
        }

        if args.trim:
            node.send("TRIM," + args.trim)
        # The Pi hardware_bridge re-asserts SAFETY on the STM32 from the
        # ESP32 interlock; MODE,MANUAL must reach BOTH chips (the laptop
        # controller forwards it to "both") or the interlock keeps stopping
        # the wheels.
        node.send("MODE,MANUAL", target="both")
        node.pump(0.5)

        r = args.rpm
        # Pure yaw+ (mecanum): FL-, FR+, RL-, RR+  -> spins in place, no travel.
        cmd = "WHEELRPM,MANUAL,{},{},{},{}".format(-r, r, -r, r)
        start = time.monotonic()
        node.send(cmd)
        node.pump(args.seconds)
        if not args.keep:
            node.send("STOP", target="both")
        node.pump(0.5)
        end = start + args.seconds
    finally:
        report["tx"] = list(node.tx_log)

    frames = [f for f in node.frames if start + args.settle <= f["_t"] <= end]
    report["n_frames"] = len(frames)
    if not frames:
        report["error"] = "no telemetry frames in the analysis window"
        print(json.dumps(report, indent=2))
        rclpy.shutdown()
        return 1

    # Diagnostic: what state did the STM32 actually report during the window?
    for key in ("mode", "safety_stop", "link_ok", "control_kind", "pid_enabled"):
        report["window_" + key] = sorted({int(f.get(key, -1)) for f in frames})

    # ESP32 side of the same window: is the encoder stream alive at all?
    esp_window = [f for f in node.esp_frames if start + args.settle <= f["_t"] <= end]
    report["n_esp_frames"] = len(esp_window)
    if esp_window:
        report["esp_rpm_mean"] = [
            round(statistics.fmean(float(f.get("rpm", [0] * 4)[i]) for f in esp_window
                                   if isinstance(f.get("rpm"), list) and len(f["rpm"]) == 4), 2)
            if any(isinstance(f.get("rpm"), list) and len(f["rpm"]) == 4 for f in esp_window)
            else None
            for i in range(4)
        ]
        counts = [f.get("encoder_count") for f in esp_window]
        report["esp_encoder_count_first"] = counts[0]
        report["esp_encoder_count_last"] = counts[-1]

    tgt = [float(v) for v in frames[-1].get("target_rpm") or [-r, r, -r, r]]
    means = mean_per_wheel(frames, "rpm")
    stdevs = [statistics.stdev([float(f["rpm"][i]) for f in frames]) if len(frames) > 1 else 0.0
              for i in range(4)]
    pwms = mean_per_wheel(frames, "pwm")

    # Same math as WheelTrimLearner: direction-normalized tracking error,
    # then subtract the 4-wheel mean so only RELATIVE spread remains.
    errs = []
    for t, m in zip(tgt, means):
        direction = 1.0 if t >= 0.0 else -1.0
        errs.append(direction * (m - t) / max(abs(t), 1.0))
    mean_err = sum(errs) / 4.0
    rel = [e - mean_err for e in errs]

    # Open-loop gain approximation: dRPM/dPWM ~ max_rpm/255 (minus a margin
    # for efficiency). 120 ~= 70% of the theoretical gain -> conservative.
    gain = 120.0
    deltas = [max(-40, min(40, int(round(-v * gain)))) for v in rel]

    cur = list(frames[-1].get("trim") or [0, 0, 0, 0])
    suggested = [max(-100, min(100, c + d)) for c, d in zip(cur, deltas)]

    report.update({
        "target_rpm": tgt,
        "measured_mean_rpm": [round(v, 2) for v in means],
        "measured_stdev_rpm": [round(v, 2) for v in stdevs],
        "pwm_mean": [round(v, 1) for v in pwms],
        "abs_error_pct": [round(100.0 * (m - t) / max(abs(t), 1.0), 2)
                          for t, m in zip(tgt, means)],
        "relative_error": [round(v, 4) for v in rel],
        "trim_current": cur,
        "trim_delta": deltas,
        "trim_suggested": suggested,
        "idle": report.get("idle"),
    })
    print(json.dumps(report, indent=2))
    print("\nTRIM line: TRIM," + ",".join(str(v) for v in suggested), file=sys.stderr)
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
