#!/usr/bin/env python3
"""Publish lifted-wheel joint states for the 8-direction calibration view.

Read-only visualization bridge:
  ESP32 encoder counts -> /joint_states for RViz 3D.

It never publishes motor/MODE/STOP commands, so it can run beside
``calibrate_mecanum_8_directions.py`` while that tool owns the STM32 command
channel.  Start ``robot_state_publisher`` and ``rviz_3d.launch.py`` separately.
"""

from __future__ import annotations

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from mecanum_robot.qos import SENSOR_QOS, STATE_QOS

WHEELS = ("front_left_wheel_joint", "front_right_wheel_joint",
          "rear_left_wheel_joint", "rear_right_wheel_joint")
DEFAULT_CPR = (1048.4, 1076.1, 1096.0, 1048.0)


class EncoderRvizBridge(Node):
    def __init__(self, rate_hz: float = 20.0):
        super().__init__("encoder_rviz_joint_bridge")
        self._counts = None
        self._base_counts = None
        self._cpr = DEFAULT_CPR
        self._last_data = 0.0
        self.pub = self.create_publisher(JointState, "/joint_states", STATE_QOS)
        self.create_subscription(String, "/robot/bridge/esp32/rx", self._on_esp, SENSOR_QOS)
        self.create_timer(1.0 / max(1.0, rate_hz), self._publish)

    def _on_esp(self, message: String) -> None:
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict) or data.get("src") != "esp32":
            return
        counts = data.get("encoder_count")
        if not isinstance(counts, list) or len(counts) != 4:
            return
        try:
            values = [int(value) for value in counts]
        except (TypeError, ValueError):
            return
        cpr = data.get("encoder_cpr")
        if isinstance(cpr, list) and len(cpr) == 4:
            try:
                parsed = tuple(float(value) for value in cpr)
                if all(value > 1.0 for value in parsed):
                    self._cpr = parsed
            except (TypeError, ValueError):
                pass
        if self._base_counts is None:
            self._base_counts = values
        self._counts = values
        self._last_data = time.monotonic()

    def _publish(self) -> None:
        if self._counts is None:
            return
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = list(WHEELS)
        # Encoder counts are relative; absolute wheel phase is irrelevant for
        # the calibration view.  Keep the first received count as zero.
        state.position = [
            (float(self._counts[i] - self._base_counts[i]) / max(1.0, self._cpr[i]))
            * 2.0 * math.pi
            for i in range(4)
        ]
        self.pub.publish(state)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=float, default=20.0)
    args = parser.parse_args()
    rclpy.init()
    node = EncoderRvizBridge(args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
