"""MIT App Inventor HTTP input routed through the laptop command arbiter.

The phone cannot grant itself motor ownership. The dashboard publishes the
selected mode; this bridge accepts movement only in MIT mode and publishes a
dedicated Twist topic, which laptop_controller checks again before driving.
"""

import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
from urllib.parse import parse_qs, urlsplit

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from .control_logic import MANUAL_PWM_MAX, in_place_turn_twist
from .qos import COMMAND_QOS

# The laptop controller deliberately zeros open-loop wheel targets below
# 100/255 of max RPM. The previous 100 PWM mapping landed just under that
# threshold after float/config conversion (about 23.4 vs 23.5 RPM), so straight
# and strafe commands were all deadbanded while diagonal active wheels passed.
# A 2-count margin clears numerical rounding without changing the UI minimum
# or requested speed ceiling.
MIN_EFFECTIVE_MOVE_PWM = 102


class MitControlServer(Node):
    def __init__(self):
        super().__init__("mit_control_server")
        self.declare_parameter("bind_address", "0.0.0.0")
        self.declare_parameter("port", 8765)
        self.declare_parameter("max_pwm", MANUAL_PWM_MAX)
        self.declare_parameter("canvas_size", 220.0)
        self.declare_parameter("joystick_radius", 88.0)
        self.declare_parameter("deadzone_px", 4.0)
        self.declare_parameter("max_speed_mps", 0.25132741228718347)
        self.mode = "STOP"
        self.mit_enabled = False
        self._state_changed = threading.Condition()
        self._last_rotation_log = 0.0
        self.publisher = self.create_publisher(Twist, "/cmd_vel_mit", COMMAND_QOS)
        self.request_pub = self.create_publisher(Bool, "/robot/mit/request", COMMAND_QOS)
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, "/robot/control_mode", self.on_mode, mode_qos)
        self.create_subscription(Bool, "/robot/mit/enabled", self.on_mit_enabled, mode_qos)
        bind_address = str(self.get_parameter("bind_address").value)
        port = int(self.get_parameter("port").value)
        if not 1 <= port <= 65535:
            raise ValueError("MIT HTTP port must be between 1 and 65535")

        node = self

        class RequestHandler(BaseHTTPRequestHandler):
            def log_message(self, _format, *_args):
                return

            def respond(self, status, body):
                payload = json.dumps(body, separators=(",", ":")).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(payload)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.end_headers()
                self.wfile.write(payload)

            def do_OPTIONS(self):
                self.respond(200, {"ok": True})

            def request_data(self):
                parsed = urlsplit(self.path)
                data = {key: values[-1] for key, values in
                        parse_qs(parsed.query, keep_blank_values=False).items()}
                if self.command == "POST":
                    length = min(8192, int(self.headers.get("Content-Length", "0")))
                    if length:
                        posted = json.loads(self.rfile.read(length).decode("utf-8"))
                        if not isinstance(posted, dict):
                            raise ValueError("JSON body must be an object")
                        data.update(posted)
                return parsed.path, data

            def handle_request(self):
                try:
                    path, data = self.request_data()
                except (ValueError, TypeError, json.JSONDecodeError, UnicodeDecodeError) as exc:
                    self.respond(400, {"ok": False, "error": f"invalid_request: {exc}"})
                    return
                active = node.mit_is_active()
                if path == "/mit":
                    raw_enable = data.get("enable")
                    if raw_enable is None:
                        self.respond(400, {"ok": False, "error": "missing_enable_0_or_1"})
                        return
                    enabled = str(raw_enable).strip().lower() in ("1", "true", "on")
                    confirmed, mode, active, error = node.request_mit_mode(
                        enabled, timeout=5.0
                    )
                    if not confirmed:
                        status = 503 if error == "dashboard_app_py_not_connected" else 504
                        self.respond(status, {
                            "ok": False, "requested": enabled,
                            "mode": mode, "mit_enabled": active,
                            "error": error or "dashboard_mode_confirmation_timeout",
                            "message": (
                                "app.py dashboard is not connected"
                                if error == "dashboard_app_py_not_connected"
                                else "app.py dashboard did not confirm the requested MIT state"
                            ),
                        })
                        return
                    self.respond(200, {
                        "ok": True, "requested": enabled,
                        "mode": mode, "mit_enabled": active,
                        "message": "MIT enabled and confirmed" if enabled
                                   else "MIT disabled and confirmed",
                    })
                    return
                if path in ("/health", "/status", "/whoami"):
                    self.respond(200, {"ok": True, "service": "mecanum_mit_control",
                                       "identity": "mecanum_robot_mit_bridge",
                                       "mode": node.mode, "mit_enabled": active})
                    return
                if path == "/stop":
                    node.publish_twist(0.0, 0.0, 0.0)
                    self.respond(200, {"ok": True, "mode": node.mode, "stopped": True})
                    return
                if path != "/move":
                    self.respond(404, {"ok": False, "error": "use /health, /status, /move or /stop"})
                    return
                if not active:
                    self.respond(409, {"ok": False, "error": "mit_disabled",
                                       "mode": node.mode, "mit_enabled": False})
                    return
                try:
                    pwm = int(float(data.get("pwm", 100)))
                    if not 0 <= pwm <= 255:
                        raise ValueError("pwm outside 0..255")
                    pwm = min(pwm, int(node.get_parameter("max_pwm").value))
                    effective_pwm = node._effective_move_pwm(pwm)
                    if "x" in data and "y" in data:
                        vx, vy = node.joystick_twist(
                            float(data["x"]), float(data["y"]), effective_pwm
                        )
                        wz = 0.0
                    elif "angle" in data:
                        vx, vy = node.angle_twist(float(data["angle"]), effective_pwm)
                        wz = 0.0
                    else:
                        direction = str(data.get("dir", "")).strip().lower()
                        if direction in ("rotl", "rotr"):
                            vx, vy, wz = in_place_turn_twist(direction)
                        else:
                            vx, vy = node.direction_twist(direction, effective_pwm)
                            wz = 0.0
                except (KeyError, TypeError, ValueError, OverflowError) as exc:
                    direction = str(data.get("dir", "")).strip()
                    node.get_logger().warning(
                        f"Rejected MIT /move request: dir={direction!r}, "
                        f"pwm={data.get('pwm', 100)!r}: {exc}"
                    )
                    body = {"ok": False, "error": f"invalid_move: {exc}"}
                    if direction:
                        body["dir"] = direction
                        body["valid_directions"] = [
                            "forward", "back", "left", "right", "fl", "fr", "bl", "br",
                            "f", "b", "l", "r", "rotl", "rotr",
                        ]
                    self.respond(400, body)
                    return
                node.publish_twist(vx, vy, wz)
                if abs(wz) > 1e-6:
                    now = time.monotonic()
                    if now - node._last_rotation_log >= 0.5:
                        node.get_logger().info(
                            f"MIT rotation HTTP accepted: dir={direction}, "
                            f"wz={wz:.3f} rad/s, mode={node.mode}, enabled={active}"
                        )
                        node._last_rotation_log = now
                self.respond(200, {"ok": True, "mode": node.mode,
                                   "vx": vx, "vy": vy, "wz": wz, "pwm": pwm,
                                   "effective_pwm": effective_pwm})

            def do_GET(self):
                self.handle_request()

            def do_POST(self):
                self.handle_request()

        self._httpd = ThreadingHTTPServer((bind_address, port), RequestHandler)
        self._httpd.daemon_threads = True
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, name="mit-control-http", daemon=True
        )
        self._http_thread.start()
        self.get_logger().info(
            f"MIT HTTP bridge listening on {bind_address}:{port}; "
            "dashboard mode gates HTTP input and laptop_controller independently gates /cmd_vel_mit"
        )

    def on_mode(self, msg: String) -> None:
        value = str(msg.data).strip().upper()
        with self._state_changed:
            self.mode = value if value in ("STOP", "MANUAL", "MIT", "AUTO", "NAV") else "STOP"
            self._state_changed.notify_all()

    def on_mit_enabled(self, msg: Bool) -> None:
        with self._state_changed:
            self.mit_enabled = bool(msg.data)
            self._state_changed.notify_all()

    def mit_is_active(self) -> bool:
        with self._state_changed:
            return self.mode == "MIT" and self.mit_enabled

    def request_mit_mode(self, enabled: bool, timeout: float = 5.0):
        """Ask the dashboard to switch ownership and wait for its state ack."""
        if self.request_pub.get_subscription_count() == 0:
            with self._state_changed:
                return (
                    False, self.mode, self.mode == "MIT" and self.mit_enabled,
                    "dashboard_app_py_not_connected",
                )
        with self._state_changed:
            self.request_pub.publish(Bool(data=bool(enabled)))
            if enabled:
                confirmed = self._state_changed.wait_for(
                    lambda: self.mode == "MIT" and self.mit_enabled,
                    timeout=max(0.0, float(timeout)),
                )
            else:
                confirmed = self._state_changed.wait_for(
                    lambda: self.mode != "MIT" and not self.mit_enabled,
                    timeout=max(0.0, float(timeout)),
                )
            return (
                confirmed, self.mode, self.mode == "MIT" and self.mit_enabled,
                None if confirmed else "dashboard_mode_confirmation_timeout",
            )

    def publish_twist(self, vx: float, vy: float, wz: float = 0.0) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.publisher.publish(message)

    def _pwm_speed(self, pwm: int) -> float:
        ceiling = max(1, min(255, int(self.get_parameter("max_pwm").value)))
        maximum = float(self.get_parameter("max_speed_mps").value)
        return self._effective_move_pwm(pwm) / 255.0 * maximum

    def _effective_move_pwm(self, pwm: int) -> int:
        """Keep stop at zero and lift a positive request above open-loop deadband."""
        ceiling = max(1, min(255, int(self.get_parameter("max_pwm").value)))
        requested = max(0, min(int(pwm), ceiling))
        if 0 < requested < 100:
            return requested
        if requested >= 100:
            return min(ceiling, max(requested, MIN_EFFECTIVE_MOVE_PWM))
        return 0

    def direction_twist(self, direction: str, pwm: int):
        # 0 degrees is forward; 90 degrees is right in the legacy app API.
        angles = {
            "forward": 0.0, "f": 0.0, "fr": 45.0, "fl": 315.0,
            "right": 90.0, "r": 90.0, "br": 135.0, "bl": 225.0,
            "back": 180.0, "b": 180.0, "left": 270.0, "l": 270.0,
        }
        if direction not in angles:
            raise ValueError("dir must be forward/back/left/right, fl/fr/bl/br, or rotl/rotr")
        angle = math.radians(angles[direction])
        speed = self._pwm_speed(pwm)
        return speed * math.cos(angle), -speed * math.sin(angle)

    def angle_twist(self, angle_degrees: float, pwm: int):
        if not math.isfinite(angle_degrees):
            raise ValueError("angle must be finite")
        angle = math.radians(angle_degrees % 360.0)
        speed = self._pwm_speed(pwm)
        return speed * math.cos(angle), -speed * math.sin(angle)

    def joystick_twist(self, x: float, y: float, pwm: int):
        canvas = float(self.get_parameter("canvas_size").value)
        radius = float(self.get_parameter("joystick_radius").value)
        deadzone = float(self.get_parameter("deadzone_px").value)
        if not all(math.isfinite(value) for value in (x, y, canvas, radius, deadzone)):
            raise ValueError("joystick coordinates must be finite")
        if canvas <= 0.0 or radius <= 0.0 or not 0.0 <= x <= canvas or not 0.0 <= y <= canvas:
            raise ValueError("joystick coordinates outside the App Inventor canvas")
        dx, dy = x - canvas / 2.0, canvas / 2.0 - y
        distance = math.hypot(dx, dy)
        if distance <= deadzone:
            return 0.0, 0.0
        speed = self._pwm_speed(pwm) * min(1.0, distance / radius)
        return speed * dy / distance, -speed * dx / distance

    def destroy_node(self):
        if getattr(self, "_httpd", None) is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MitControlServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
