#!/usr/bin/env python3
"""Run the eight mecanum wheel patterns at the STM32's maximum direct PWM."""

import json
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from mecanum_robot.qos import COMMAND_QOS, SENSOR_QOS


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
PWM = 255
SECONDS = 10.0
PAUSE = 2.0
ORDER = tuple(PATTERNS)


class TestNode(Node):
    def __init__(self):
        super().__init__("mecanum_max_pwm_test")
        self.stm = []
        self.esp = []
        # robot_controller is the sole owner of the bridge TX topics. Route
        # every command through /robot/command so the ESP motion hint and STM
        # PWM command reach the hardware in the same way as dashboard input.
        self.command_pub = self.create_publisher(String, "/robot/command", COMMAND_QOS)
        self.create_subscription(String, "/robot/bridge/stm32/rx", self.on_stm, SENSOR_QOS)
        # The Pi bridge offers SENSOR_QOS (best effort) on raw ESP telemetry.
        # A reliable subscriber is QoS-incompatible and silently sees nothing.
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, SENSOR_QOS)

    def on_stm(self, msg):
        try:
            d = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if d.get("src") == "stm32" and isinstance(d.get("rpm"), list):
            self.stm.append((time.monotonic(), d))

    def on_esp(self, msg):
        try:
            d = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if d.get("src") == "esp32" and isinstance(d.get("encoder_count"), list):
            self.esp.append((time.monotonic(), d))

    def spin(self, duration):
        until = time.monotonic() + duration
        next_hb = 0.0
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if now >= next_hb:
                next_hb = now + 0.10

    def send(self, text, target="stm32"):
        self.command_pub.publish(String(data=json.dumps(
            {"target": target, "command": text}, separators=(",", ":")
        )))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=SECONDS)
    parser.add_argument("--pause", type=float, default=PAUSE)
    parser.add_argument("--directions", default=",".join(ORDER))
    args = parser.parse_args()
    directions = [name.strip() for name in args.directions.split(",") if name.strip()]
    if not directions or any(name not in PATTERNS for name in directions):
        raise ValueError("unknown or empty direction list")
    # Keep Python's KeyboardInterrupt handling so the finally block can send STOP.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TestNode()
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.command_pub.get_subscription_count():
                break
        if not node.command_pub.get_subscription_count():
            raise RuntimeError("robot_controller command topic is not connected")

        node.spin(0.5)
        node.send("MODE,MANUAL", target="both")
        # MANUAL is the controller's supported path for updating ESP32's
        # safety-gated motion hint. Direct bridge publishing is ignored.
        node.send("MANUAL,0,255,0", target="esp32")
        ready_until = time.monotonic() + 4.0
        next_mode_refresh = time.monotonic() + 0.4
        while time.monotonic() < ready_until:
            node.spin(0.1)
            if time.monotonic() >= next_mode_refresh:
                node.send("MODE,MANUAL", target="both")
                node.send("MANUAL,0,255,0", target="esp32")
                next_mode_refresh = time.monotonic() + 0.4
            stm_ready = bool(node.stm) and int(node.stm[-1][1].get("mode", -1)) == 1 and int(node.stm[-1][1].get("safety_stop", 1)) == 0
            if stm_ready:
                break
        stm_ready = bool(node.stm) and int(node.stm[-1][1].get("mode", -1)) == 1 and int(node.stm[-1][1].get("safety_stop", 1)) == 0
        if not stm_ready:
            raise RuntimeError(
                f"safety handshake incomplete; no motor command sent "
                f"STM32={node.stm[-1][1] if node.stm else 'no telemetry'}; "
                f"ESP32={node.esp[-1][1] if node.esp else 'no compatible telemetry'})"
            )
        if not node.esp:
            print("Warning: ESP32 telemetry is not visible through DDS; using STM32 safety/RPM feedback.", flush=True)

        print(f"Starting max-PWM check: PWM={PWM}, {args.seconds:.1f}s each, {args.pause:.1f}s pause", flush=True)
        for name in directions:
            pattern = PATTERNS[name]
            start = time.monotonic()
            base = node.esp[-1][1].get("encoder_count", [0, 0, 0, 0]) if node.esp else [0] * 4
            cmd = "PWM4," + ",".join(str(PWM * x) for x in pattern)
            end = start + args.seconds
            next_cmd = start
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                if now >= next_cmd:
                    node.send(cmd)
                    node.send("MANUAL,0,255,0", target="esp32")
                    next_cmd = now + 0.10
            node.send("PWM4,0,0,0,0")
            node.spin(args.pause)
            samples = [d for t, d in node.stm if start + min(1.0, args.seconds * 0.25) <= t <= end]
            enc = node.esp[-1][1].get("encoder_count", base) if node.esp else base
            delta = [int(enc[i]) - int(base[i]) for i in range(4)]
            rpm = [round(sum(float(d["rpm"][i]) for d in samples) / len(samples), 1)
                   if samples else None for i in range(4)]
            latest = samples[-1] if samples else {}
            esp_latest = node.esp[-1][1] if node.esp else {}
            print(f"{name:15s} cmd={tuple(PWM*x for x in pattern)!s:24s} rpm={rpm} pwm_fb={latest.get('pwm')} mode={latest.get('mode')} safety={latest.get('safety_stop')} esp_mode={esp_latest.get('mode')} esp_safety={esp_latest.get('safety_stop')} encoder_delta={delta} samples={len(samples)}", flush=True)
            active = [i for i, sign in enumerate(pattern) if sign]
            if samples and active and all(
                    rpm[i] is not None and abs(rpm[i]) < 1.0 and abs(delta[i]) < 3
                    for i in active):
                raise RuntimeError(f"{name}: no active wheel responded; aborting remaining directions")
    finally:
        try:
            node.send("PWM4,0,0,0,0")
            node.send("STOP", target="both")
            node.spin(0.4)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
