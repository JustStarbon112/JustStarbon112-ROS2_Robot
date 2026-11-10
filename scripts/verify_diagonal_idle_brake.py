#!/usr/bin/env python3
"""Low-PWM, standalone check of zero-command wheel braking on diagonal moves.

Run only with the chassis secured and all wheels clear of the floor. Does not
start app.py, reset the Pi gateway, or persist any motor configuration.
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from mecanum_robot.qos import COMMAND_QOS, SENSOR_QOS


DIRECTIONS = {
    "forward_left": (0, 1, 1, 0),
    "reverse_right": (0, -1, -1, 0),
    "forward_right": (1, 0, 0, 1),
    "reverse_left": (-1, 0, 0, -1),
}


class Check(Node):
    def __init__(self):
        super().__init__("mecanum_diagonal_idle_brake_check")
        self.stm_pub = self.create_publisher(String, "/robot/bridge/stm32/tx", COMMAND_QOS)
        self.esp_pub = self.create_publisher(String, "/robot/bridge/esp32/tx", COMMAND_QOS)
        self.stm = None
        self.esp = None
        self.create_subscription(String, "/robot/bridge/stm32/rx", self.on_stm, SENSOR_QOS)
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, SENSOR_QOS)

    @staticmethod
    def decode(msg):
        try:
            value = json.loads(msg.data)
            return value if isinstance(value, dict) else None
        except (ValueError, TypeError):
            return None

    def on_stm(self, msg):
        self.stm = self.decode(msg)

    def on_esp(self, msg):
        self.esp = self.decode(msg)

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send(self, value, target="stm"):
        msg = String(data=value)
        if target == "stm":
            self.stm_pub.publish(msg)
        else:
            self.esp_pub.publish(msg)

    def assert_ready(self):
        if not self.stm or int(self.stm.get("link_ok", 0)) != 1:
            raise RuntimeError("STM32 telemetry/link không sẵn sàng")
        if int(self.stm.get("mode", -1)) != 1:
            raise RuntimeError(f"STM32 chưa ở MANUAL an toàn: {self.stm}")
        if not self.esp or int(self.esp.get("mode", -1)) != 1:
            raise RuntimeError(f"ESP32 chưa ở MANUAL: {self.esp}")

    def wait_interlock_clear(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        next_hint = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_hint:
                self.send("MANUAL,0,255,0", "esp")
                next_hint = now + 0.1
            rclpy.spin_once(self, timeout_sec=0.02)
            self.assert_ready()
            if (int(self.stm.get("safety_stop", 1)) == 0
                    and int(self.esp.get("safety_stop", 1)) == 0):
                return
        raise RuntimeError("Safety interlock không nhả sau khi gia hạn MANUAL hint")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Check()
    started = False
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.stm_pub.get_subscription_count() and node.esp_pub.get_subscription_count():
                break
        else:
            raise RuntimeError("Không thấy subscriber Pi gateway cho STM32/ESP32")

        peers = [
            p for topic in ("/robot/bridge/stm32/tx", "/robot/bridge/esp32/tx")
            for p in node.get_publishers_info_by_topic(topic)
            if p.node_name != node.get_name()
        ]
        if peers:
            raise RuntimeError("Có controller khác đang publish lệnh; hủy để tránh tranh quyền")

        end = time.monotonic() + 6.0
        next_send = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                node.send("MODE,MANUAL", "stm")
                node.send("MODE,MANUAL", "esp")
                node.send("MANUAL,0,255,0", "esp")
                next_send = now + 0.1
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.stm and node.esp:
                if (int(node.stm.get("mode", -1)) == 1
                        and int(node.stm.get("safety_stop", 1)) == 0
                        and int(node.esp.get("mode", -1)) == 1
                        and int(node.esp.get("safety_stop", 1)) == 0):
                    break
        node.assert_ready()
        started = True

        for name, pattern in DIRECTIONS.items():
            node.wait_interlock_clear()
            base = list(node.esp.get("encoder_count", [0, 0, 0, 0]))
            command = "PWM4," + ",".join(str(115 * value) for value in pattern)
            end = time.monotonic() + 3.0
            next_send = 0.0
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= next_send:
                    node.send("MANUAL,0,255,0", "esp")
                    # Do not send motion while either board still reports a
                    # safety stop. The next telemetry sample may clear a stale
                    # inter-phase hint, but the interlock is never bypassed.
                    esp_safe = int((node.esp or {}).get("safety_stop", 1)) == 0
                    stm_safe = int((node.stm or {}).get("safety_stop", 1)) == 0
                    node.send(command if esp_safe and stm_safe else "PWM4,0,0,0,0", "stm")
                    next_send = now + 0.1
                rclpy.spin_once(node, timeout_sec=0.02)
                node.assert_ready()
            # Snapshot while the diagonal command is still active. Do not
            # include coasting after PWM4=0 in the idle-wheel measurement.
            active_counts = list((node.esp or {}).get("encoder_count", base))
            active_pwm = (node.stm or {}).get("pwm")
            node.send("PWM4,0,0,0,0", "stm")
            node.spin_for(0.1)
            delta = [int(active_counts[i]) - int(base[i]) for i in range(4)]
            inactive = [i for i, value in enumerate(pattern) if value == 0]
            print(f"{name}: encoder_delta={delta}; idle_wheel_delta="
                  f"{[delta[i] for i in inactive]}; active_pwm_feedback="
                  f"{active_pwm}", flush=True)
            if name != "reverse_left":
                node.spin_for(2.0)
        print("Diagonal idle-brake check complete; interpret encoder deltas with visual wheel check.", flush=True)
    finally:
        if started:
            node.send("PWM4,0,0,0,0", "stm")
            node.spin_for(0.2)
            node.send("STOP", "stm")
            node.spin_for(0.5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
