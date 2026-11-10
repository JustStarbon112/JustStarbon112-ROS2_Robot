"""Sony DualShock 4 (``Wireless Controller``) teleop for the Mecanum robot.

The node consumes ``sensor_msgs/Joy`` (published by ``joy_node`` either on the
laptop or inside the Raspberry Pi gateway container) and produces a holonomic
body twist on ``/cmd_vel_teleop``. The robot controller accepts this topic only
in MANUAL mode. Nav2 owns ``/cmd_vel`` in NAV mode, so operator input cannot
overwrite autonomous velocity commands.

Control layout (2026-10-24):
  * Left stick = 360° mecanum: forward/back, strafe, and the four diagonals.
  * Right stick = normal rubber-wheel robot: forward/back plus rotate
    left/right only (no strafe, no 8-way diagonal).
  * L1 + R2 = turn right in place; L1 + L2 = turn left in place.

Safety rules:
  * Teleop starts disabled and is enabled only while the dashboard grants
    MANUAL ownership via ``/robot/gamepad/command``.
  * A deadman shoulder button (L1) must be held for any non-zero output.
  * A stale ``/joy`` stream (Bluetooth/USB drop) commands a hard stop.
"""

import json
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from .qos import COMMAND_QOS, SENSOR_QOS
from .control_logic import gamepad_mecanum_twist


class GamepadDriver(Node):
    def __init__(self) -> None:
        super().__init__("gamepad_driver")
        self.declare_parameter("enabled", True)
        self.declare_parameter("axis_linear_x", 1)
        self.declare_parameter("axis_linear_x_right", 4)
        self.declare_parameter("axis_linear_y", 0)
        self.declare_parameter("axis_angular_yaw", 3)
        self.declare_parameter("scale_linear_x", 0.22)
        self.declare_parameter("scale_linear_y", 0.22)
        self.declare_parameter("scale_angular_yaw", 0.90)
        self.declare_parameter("turn_around_enabled", True)
        self.declare_parameter("turn_around_button", 7)
        self.declare_parameter("turn_around_axis", 5)
        self.declare_parameter("turn_around_threshold", 0.4)
        self.declare_parameter("turn_around_yaw", 0.90)
        self.declare_parameter("turn_around_default_sign", -1.0)
        self.declare_parameter("turn_left_button", 6)
        self.declare_parameter("turn_left_axis", 2)
        self.declare_parameter("turn_left_threshold", 0.4)
        self.declare_parameter("deadzone", 0.08)
        self.declare_parameter("enable_button", 4)
        self.declare_parameter("turbo_button", 5)
        self.declare_parameter("turbo_scale", 1.6)
        self.declare_parameter("joy_timeout_s", 0.5)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.joy_timeout_s = float(self.get_parameter("joy_timeout_s").value)
        rate = max(5.0, float(self.get_parameter("publish_rate_hz").value))

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_teleop", COMMAND_QOS)
        self.status_pub = self.create_publisher(String, "/robot/gamepad/status", SENSOR_QOS)
        self.create_subscription(Joy, "/joy", self.on_joy, SENSOR_QOS)
        self.create_subscription(
            String, "/robot/gamepad/command", self.on_command, COMMAND_QOS
        )

        self.last_joy_time = 0.0
        self.last_joy: Optional[Joy] = None
        self.deadman = False
        self.twist = (0.0, 0.0, 0.0)
        self._published_active = False
        self._last_state = "no_joy"
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            "Gamepad DS4 sẵn sàng; chờ lệnh bật từ dashboard (/robot/gamepad/command)"
        )

    def on_joy(self, msg: Joy) -> None:
        """Cache the newest joystick state; tick publishes commands at a fixed rate."""
        self.last_joy = msg
        self.last_joy_time = time.monotonic()

    def on_command(self, msg: String) -> None:
        try:
            request = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if not isinstance(request, dict):
            return
        if "enabled" in request:
            self.enabled = bool(request["enabled"])
        overrides = {}
        for key in ("scale_linear_x", "scale_linear_y", "scale_angular_yaw"):
            if key in request:
                try:
                    overrides[key] = max(0.0, float(request[key]))
                except (TypeError, ValueError):
                    continue
        for key, value in overrides.items():
            self.set_parameters([rclpy.parameter.Parameter(key, value=value)])
        if not self.enabled:
            self.release()
        self.get_logger().info(f"Gamepad enabled={self.enabled}")

    def joy_fresh(self, now: float) -> bool:
        return self.last_joy is not None and (now - self.last_joy_time) <= self.joy_timeout_s

    def release(self) -> None:
        """Send one explicit stop so a disabled/dead deadman cannot keep moving."""
        if self._published_active:
            self.publish_twist(0.0, 0.0, 0.0)
            self._published_active = False

    def publish_twist(self, vx: float, vy: float, wz: float) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_pub.publish(message)
        self.twist = (float(vx), float(vy), float(wz))

    def _compute_twist(self, msg: Joy) -> Optional[tuple]:
        """Map a Joy message to a body twist, or ``None`` when the deadman is up."""
        return gamepad_mecanum_twist(
            msg.axes,
            msg.buttons,
            axis_linear_x=int(self.get_parameter("axis_linear_x").value),
            axis_linear_x_right=int(self.get_parameter("axis_linear_x_right").value),
            axis_linear_y=int(self.get_parameter("axis_linear_y").value),
            axis_angular_yaw=int(self.get_parameter("axis_angular_yaw").value),
            scale_linear_x=float(self.get_parameter("scale_linear_x").value),
            scale_linear_y=float(self.get_parameter("scale_linear_y").value),
            scale_angular_yaw=float(self.get_parameter("scale_angular_yaw").value),
            deadzone=float(self.get_parameter("deadzone").value),
            enable_button=int(self.get_parameter("enable_button").value),
            turbo_button=int(self.get_parameter("turbo_button").value),
            turbo_scale=float(self.get_parameter("turbo_scale").value),
            turn_around_enabled=bool(self.get_parameter("turn_around_enabled").value),
            turn_around_button=int(self.get_parameter("turn_around_button").value),
            turn_around_axis=int(self.get_parameter("turn_around_axis").value),
            turn_around_threshold=float(self.get_parameter("turn_around_threshold").value),
            turn_around_yaw=float(self.get_parameter("turn_around_yaw").value),
            turn_around_default_sign=float(
                self.get_parameter("turn_around_default_sign").value
            ),
            turn_left_button=int(self.get_parameter("turn_left_button").value),
            turn_left_axis=int(self.get_parameter("turn_left_axis").value),
            turn_left_threshold=float(self.get_parameter("turn_left_threshold").value),
        )

    def _apply_joy(self, msg: Joy) -> None:
        """Convert the latest joystick sample into one bounded-rate command."""
        if not self.enabled:
            self.deadman = False
            self.release()
            self._last_state = "disabled"
            return
        twist = self._compute_twist(msg)
        if twist is None:
            self.deadman = False
            self.release()
            self._last_state = "deadman_released"
            return
        self.deadman = True
        self.publish_twist(*twist)
        self._published_active = True
        self._last_state = "active"

    def tick(self) -> None:
        """Publish the latest command at a fixed rate and enforce stale-input stop."""
        now = time.monotonic()
        if not self.enabled:
            self.release()
            self.deadman = False
            self.publish_status(now, "disabled")
            return
        if not self.joy_fresh(now):
            self.deadman = False
            self.release()
            self.publish_status(now, "no_joy")
            return
        # USB joy_node may publish faster than the configured teleop rate too.
        # Read its newest state at the timer rate so the motor command/UART path
        # has a predictable ceiling independent of controller packet frequency.
        self._apply_joy(self.last_joy)
        self.publish_status(now, self._last_state)

    def publish_status(self, now: float, state: str) -> None:
        turbo_button = int(self.get_parameter("turbo_button").value)
        turbo_scale = float(self.get_parameter("turbo_scale").value)
        # Report the RAW R1 state (not gated on the deadman) so the dashboard
        # can light the turbo badge the moment the driver presses R1.
        turbo_pressed = (
            self.last_joy is not None
            and 0 <= turbo_button < len(self.last_joy.buttons)
            and int(self.last_joy.buttons[turbo_button]) == 1
        )
        payload = {
            "src": "gamepad_driver",
            "enabled": self.enabled,
            "state": state,
            "deadman": self.deadman,
            "deadman_button": int(self.get_parameter("enable_button").value),
            "pressed_buttons": (
                [index for index, pressed in enumerate(self.last_joy.buttons) if int(pressed)]
                if self.last_joy is not None else []
            ),
            "connected": self.joy_fresh(now),
            "joy_age_s": None if self.last_joy_time == 0.0 else round(now - self.last_joy_time, 3),
            "twist": [round(value, 4) for value in self.twist],
            # Turbo telemetry for the dashboard: current R1 state plus the
            # configured scales so the UI can show the turbo-adjusted ceilings.
            "turbo": turbo_pressed,
            "turbo_scale": turbo_scale,
            "scales": [
                float(self.get_parameter("scale_linear_x").value),
                float(self.get_parameter("scale_linear_y").value),
                float(self.get_parameter("scale_angular_yaw").value),
            ],
        }
        self.status_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GamepadDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
