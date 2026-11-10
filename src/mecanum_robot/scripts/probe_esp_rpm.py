#!/usr/bin/env python3
"""Pin down how the ESP32 derives its ``rpm`` from the encoder counts.

The saturation run showed the ``rpm`` the ESP32 reports (~75) being
~12% lower than the rate the raw counts imply (~85).  Either the count
rate or the ``rpm`` field is wrong, and the difference decides whether
the STM32's wheel-speed loop drives the motors 12% too fast.

Three independent views of the same wheel are compared:

1. the count rate measured on the laptop from ``encoder_count``,
2. the absolute angle the ESP32 derives (``wheel_deg``), which needs no
   time base at all, and
3. the ``rpm`` field, which is a count delta divided by the firmware's
   own sample interval.

The firmware's own configuration is read back with ``GETCFG`` so the CPR
the ESP32 actually uses is known instead of assumed.
"""

from __future__ import annotations

import json
import math
import sys
import time
from typing import Dict, List, Optional

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
except ImportError:
    print("ROS 2 chưa được source.", file=sys.stderr)
    raise SystemExit(2)

CPR = (1048.4, 1076.1, 1096.0, 1048.0)
WHEEL_NAMES = ("FL", "FR", "RL", "RR")


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("rpm_probe")
        self.frames: List[Dict] = []
        self.cfg: List[str] = []
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, qos_profile_sensor_data)
        self.tx = self.create_publisher(String, "/robot/bridge/esp32/tx", 10)
        self.tx_cmd = self.create_publisher(String, "/robot/command", 10)

    def on_esp(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get("status"):
            self.cfg.append(msg.data)
            return
        if "encoder_count" not in data:
            return
        self.frames.append({"t": time.monotonic(), "d": data})

    def send(self, command: str) -> None:
        self.tx.publish(String(data=command))

    def cmd(self, target: str, command: str) -> None:
        """Route a command through the controller, the only command owner."""
        self.tx_cmd.publish(
            String(data=json.dumps({"target": target, "command": command}, separators=(",", ":")))
        )


def main() -> int:
    rclpy.init()
    node = Probe()
    node.tx_pwm = node.create_publisher(String, "/robot/bridge/stm32/tx", 10)
    # The controller owns the command channel: MODE,MANUAL is required, or the
    # ESP32 stays in STOP and the Pi relays SAFETY,1 to the STM32.
    node.cmd("both", "MODE,MANUAL")
    time.sleep(1.5)

    # Read the firmware's own configuration back.
    node.cmd("esp32", "GETCFG")
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    # Spin one wheel at a constant PWM and record the frames.  The command
    # has to travel through the controller: it is the only publisher of the
    # bridge's transmit topics.
    node.cmd("stm32", "PIDEN,0")
    time.sleep(0.4)
    node.cmd("stm32", "PWM4,200,0,0,0")
    end = time.monotonic() + 8.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    node.cmd("stm32", "PWM4,0,0,0,0")
    time.sleep(1.0)

    print("=" * 78)
    print("GETCFG tu firmware:")
    for line in node.cfg:
        print("  ", line)
    if not node.frames:
        print("KHONG NHAN DUOC FRAME")
        return 1

    print(f"\nSo frame nhan duoc: {len(node.frames)}")
    # Use the steady middle of the run.
    frames = node.frames[len(node.frames) // 4: 3 * len(node.frames) // 4]
    first, last = frames[0], frames[-1]
    dt = last["t"] - first["t"]
    print(f"Cua quan sat: {dt:.3f}s\n")

    for index, name in enumerate(WHEEL_NAMES):
        c0 = first["d"]["encoder_count"][index]
        c1 = last["d"]["encoder_count"][index]
        rate = (c1 - c0) / dt
        deg0 = first["d"]["wheel_deg"][index]
        deg1 = last["d"]["wheel_deg"][index]
        deg_rate = (deg1 - deg0) / dt
        rpm = last["d"]["rpm"][index]
        m0 = first["d"]["wheel_m"][index]
        m1 = last["d"]["wheel_m"][index]
        m_rate = (m1 - m0) / dt

        print(f"--- {name} ---")
        print(f"  count rate         = {rate:9.2f} counts/s")
        print(f"  -> rpm theo count   = {rate / CPR[index] * 60:9.2f} rpm")
        print(f"  wheel_deg rate     = {deg_rate:9.3f} deg/s  -> {deg_rate / 6:8.2f} rpm")
        print(f"  wheel_m rate       = {m_rate:9.5f} m/s")
        print(f"  rpm ma ESP32 bao   = {rpm:9.2f} rpm")
        implied_cpr = rate / (rpm / 60.0) if rpm else 0.0
        print(f"  => CPR ma firmware dung = {implied_cpr:7.1f} counts/rev")
        print(f"     (ROS2 dang dung      = {CPR[index]:7.1f})")
        # What sample interval must the firmware have used?
        implied_dt = ((c1 - c0) / CPR[index] * 60.0 / rpm) if rpm else 0.0
        print(f"  => dt ma firmware dung  = {implied_dt * 1000:7.2f} ms cho {dt * 1000:.1f} ms do")
        print(f"  => ti le dt           = {implied_dt / dt if dt else 0:.4f}")
        print()

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
