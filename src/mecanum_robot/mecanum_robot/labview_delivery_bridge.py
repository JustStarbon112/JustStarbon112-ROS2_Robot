#!/usr/bin/env python3
"""One-way Nav2 telemetry bridge to the LabVIEW computer.

This node deliberately has no Nav2 action client and opens no command listener.
The dashboard owns all navigation goals; this node only forwards route events
and pose/velocity telemetry to the configured Windows TCP telemetry receiver.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class LabviewTelemetryBridge(Node):
    def __init__(self) -> None:
        super().__init__("labview_delivery_bridge")
        self.latest_pose = None
        self.pose_time = 0.0
        self.latest_twist = None
        self.twist_time = 0.0
        self.route_active = False
        self.route_id = ""
        self.active_goal = {}
        self.stopping = threading.Event()
        self.remote_lock = threading.Lock()
        self.remote_send_lock = threading.Lock()
        self.remote_socket = None
        self.remote_target = None
        self.status_pub = self.create_publisher(String, "/robot/labview/tcp_status", 10)
        self.create_subscription(String, "/robot/nav2/route_status", self._on_route_status, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot/labview/tcp_config", self._on_tcp_config, qos)
        self.create_timer(0.5, self._publish_telemetry)
        self.get_logger().info(
            "Telemetry only: subscribes /robot/nav2/route_status, /amcl_pose, /odom; no Nav2 goals accepted"
        )

    def _status(self, status: str, detail: str = "") -> None:
        self.status_pub.publish(String(data=json.dumps(
            {"status": status, "detail": detail}, separators=(",", ":")
        )))

    def _on_tcp_config(self, message: String) -> None:
        try:
            data = json.loads(message.data)
            enabled = bool(data.get("enabled", True))
            host = str(data.get("host", "")).strip()
            port = int(data.get("port", 5002))
            if enabled and (not host or not 1 <= port <= 65535):
                raise ValueError("Địa chỉ TCP telemetry không hợp lệ")
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self._status("ERROR", str(exc))
            return
        target = (host, port) if enabled else None
        with self.remote_lock:
            old, self.remote_socket = self.remote_socket, None
            self.remote_target = target
        if old:
            try:
                old.close()
            except OSError:
                pass
        if target:
            threading.Thread(target=self._connect, args=target, daemon=True).start()
        else:
            self._status("DISCONNECTED")

    def _connect(self, host: str, port: int) -> None:
        self._status("CONNECTING", f"{host}:{port}")
        while not self.stopping.is_set():
            with self.remote_lock:
                if self.remote_target != (host, port) or self.remote_socket is not None:
                    return
            try:
                conn = socket.create_connection((host, port), timeout=3)
                conn.settimeout(None)
                with self.remote_lock:
                    if self.remote_target != (host, port):
                        conn.close()
                        return
                    self.remote_socket = conn
                self._status("CONNECTED", f"{host}:{port}")
                return
            except OSError as exc:
                self._status("RETRYING", str(exc))
                self.stopping.wait(3)

    def _send(self, event: dict) -> None:
        with self.remote_lock:
            conn = self.remote_socket
        if conn is None:
            return
        try:
            wire = (json.dumps(event, separators=(",", ":"), allow_nan=False) + "\r\n").encode()
            with self.remote_send_lock:
                conn.sendall(wire)
        except (OSError, ValueError) as exc:
            with self.remote_lock:
                if self.remote_socket is conn:
                    self.remote_socket = None
            try:
                conn.close()
            except OSError:
                pass
            self._status("RETRYING", str(exc))
            target = self.remote_target
            if target:
                threading.Thread(target=self._connect, args=target, daemon=True).start()

    def _on_route_status(self, message: String) -> None:
        try:
            event = json.loads(message.data)
            if not isinstance(event, dict):
                return
        except (TypeError, json.JSONDecodeError):
            return
        status = str(event.get("status", "")).upper()
        if status in {"SENDING", "ACTIVE", "TELEMETRY"}:
            self.route_active = True
            self.route_id = str(event.get("route_id", self.route_id))
            self.active_goal.update({k: event[k] for k in ("goal_label", "goal_x", "goal_y") if k in event})
        elif status in {"DONE", "FAILED", "ERROR", "CANCELED", "CANCELLED", "REJECTED", "ROUTE_DONE"}:
            if event.get("route_complete") or status in {"ROUTE_DONE", "FAILED", "ERROR", "CANCELED", "CANCELLED", "REJECTED"}:
                self.route_active = False
        event.setdefault("type", "robot_status")
        event.setdefault("time", time.time())
        pose, twist = self._motion()
        event.update(pose)
        event.update(twist)
        event.setdefault("reached", status == "DONE")
        event.setdefault("indicator_on", status == "DONE")
        event.setdefault("indicator_label", event.get("goal_label", "") if status == "DONE" else "")
        self._send(event)

    def _on_pose(self, message: PoseWithCovarianceStamped) -> None:
        if message.header.frame_id.lstrip("/") != "map":
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.latest_pose = {"map_x": p.x, "map_y": p.y, "map_yaw": yaw}
        self.pose_time = time.monotonic()

    def _on_odom(self, message: Odometry) -> None:
        t = message.twist.twist
        self.latest_twist = {"vx": t.linear.x, "vy": t.linear.y, "wz": t.angular.z}
        self.twist_time = time.monotonic()

    def _motion(self) -> tuple[dict, dict]:
        now = time.monotonic()
        pose_ok = self.latest_pose is not None and now - self.pose_time < 1.5
        twist_ok = self.latest_twist is not None and now - self.twist_time < 1.5
        return (
            {"map_pose_valid": pose_ok, **(self.latest_pose if pose_ok else {"map_x": None, "map_y": None, "map_yaw": None})},
            {"odom_twist_valid": twist_ok, **(self.latest_twist if twist_ok else {"vx": None, "vy": None, "wz": None})},
        )

    def _publish_telemetry(self) -> None:
        if not self.route_active:
            return
        pose, twist = self._motion()
        event = {"type": "robot_status", "status": "TELEMETRY",
                 "route_id": self.route_id, **self.active_goal, **pose, **twist, "time": time.time()}
        self._send(event)

    def destroy_node(self):
        self.stopping.set()
        with self.remote_lock:
            conn, self.remote_socket = self.remote_socket, None
            self.remote_target = None
        if conn:
            try:
                conn.close()
            except OSError:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    import rclpy
    rclpy.init(args=args)
    node = LabviewTelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
