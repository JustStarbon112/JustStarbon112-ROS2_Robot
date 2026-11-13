#!/usr/bin/env python3
"""Send confirmed Nav2 station arrivals to the LabVIEW TCP server.

LabVIEW is the TCP server. This ROS 2 node is a client and sends one UTF-8
JSON record per line using the exact two-field cluster in labview_ROS2.vi.
"""

from __future__ import annotations

import json
import queue
import re
import socket
import threading
import time
import unicodedata

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def station_for_label(label: object) -> str:
    """Map saved waypoint labels such as A, Tram A, or Diem A to A/B/C."""
    text = unicodedata.normalize("NFKD", str(label or ""))
    text = "".join(ch for ch in text if not unicodedata.combining(ch))
    key = re.sub(r"[^a-z0-9]+", " ", text.casefold()).strip()
    aliases = {
        "a": "A", "station a": "A", "tram a": "A",
        "diem a": "A", "station-a": "A", "tram-a": "A",
        "b": "B", "station b": "B", "tram b": "B",
        "diem b": "B", "station-b": "B", "tram-b": "B",
        "c": "C", "station c": "C", "tram c": "C",
        "diem c": "C", "station-c": "C", "tram-c": "C",
    }
    if key in aliases:
        return aliases[key]
    # Accept descriptive labels only when they explicitly identify a station
    # (e.g. "Diem den A giao hang"); never infer A/B/C from an arbitrary word.
    match = re.search(
        r"\b(?:station|tram|diem(?:\s+den)?|destination|point)\s+([abc])\b",
        key,
    )
    return match.group(1).upper() if match else ""


class LabviewTcpSender(Node):
    def __init__(self) -> None:
        super().__init__("labview_tcp_sender")
        # Empty host keeps the TCP client idle until the dashboard's Connect
        # button is pressed, allowing LabVIEW to start listening first.
        self.declare_parameter("host", "")
        self.declare_parameter("port", 5000)
        self.declare_parameter("reconnect_sec", 2.0)
        self.declare_parameter("telemetry_period_sec", 0.5)
        self.host = str(self.get_parameter("host").value).strip()
        self.port = int(self.get_parameter("port").value)
        self.reconnect_sec = max(0.5, float(self.get_parameter("reconnect_sec").value))
        self.telemetry_period = max(0.1, float(self.get_parameter("telemetry_period_sec").value))

        self.status_pub = self.create_publisher(String, "/robot/labview/tcp_status", 10)
        self.create_subscription(String, "/robot/nav2/route_status", self._on_route, 10)
        config_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, "/robot/labview/tcp_config", self._on_config, config_qos)

        self.lock = threading.RLock()
        self.target_changed = threading.Event()
        self.outgoing: queue.Queue[dict[str, object]] = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.station_id = ""
        self.last_station_label = ""
        self.create_timer(self.telemetry_period, self._queue_telemetry)
        self.worker = threading.Thread(target=self._tcp_worker, name="labview-tcp", daemon=True)
        self.worker.start()
        self.get_logger().info(
            "LabVIEW TCP sender ready; waiting for dashboard Connect and confirmed Nav2 station arrivals"
        )

    def _publish_status(self, status: str, detail: str = "") -> None:
        msg = String()
        msg.data = json.dumps({"status": status, "detail": detail}, separators=(",", ":"))
        self.status_pub.publish(msg)

    def _on_config(self, msg: String) -> None:
        try:
            config = json.loads(msg.data)
            enabled = bool(config.get("enabled", True))
            host = str(config.get("host", "")).strip()
            port = int(config.get("port", 5000))
            if enabled and (not host or not 1 <= port <= 65535):
                raise ValueError("IP/port TCP LabVIEW không hợp lệ")
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self._publish_status("ERROR", str(exc))
            return

        with self.lock:
            self.host, self.port = (host, port) if enabled else ("", 0)
        self.target_changed.set()
        self._publish_status("CONNECTING" if enabled else "DISCONNECTED", f"{host}:{port}" if enabled else "")

    def _on_route(self, msg: String) -> None:
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict):
                return
        except (TypeError, json.JSONDecodeError):
            return

        status = str(event.get("status", "")).upper()
        with self.lock:
            if status == "DONE" and bool(event.get("reached", False)):
                label = event.get("indicator_label") or event.get("goal_label")
                station = station_for_label(label)
                if station:
                    # Keep the last confirmed station latched while Nav2 sends
                    # the next goal. The delivery loop advances after 300 ms;
                    # clearing on SENDING made the LED pulse too briefly for
                    # LabVIEW's TCP Read/UI loop to display it reliably.
                    self.station_id = station
                    self.last_station_label = str(label or station)
                    self.get_logger().info(
                        f"Nav2 confirmed station {station} ({self.last_station_label}); "
                        "holding LabVIEW indicator until the next confirmed arrival."
                    )
                else:
                    self.get_logger().warning(
                        f"Nav2 arrived at label '{label}', which does not map to A/B/C; "
                        "rename the saved map point A, B, or C (or Station A/B/C)."
                    )
            self._enqueue_locked()

    def _queue_telemetry(self) -> None:
        with self.lock:
            self._enqueue_locked()

    def _enqueue_locked(self) -> None:
        station = self.station_id if self.station_id in {"A", "B", "C"} else ""
        # `confidence` is an arrival confirmation score: Nav2 success is 1.0;
        # no confirmed station is 0.0. It is not an invented AI probability.
        packet = {"target_station": station, "confidence": 1.0 if station else 0.0}
        try:
            self.outgoing.put_nowait(packet)
        except queue.Full:
            try:
                self.outgoing.get_nowait()
            except queue.Empty:
                pass
            try:
                self.outgoing.put_nowait(packet)
            except queue.Full:
                pass

    def _tcp_worker(self) -> None:
        conn = None
        connected_target = None
        last_logged_station = None
        while not self.stop_event.is_set():
            with self.lock:
                target = (self.host, self.port) if self.host and self.port else None

            if target != connected_target:
                if conn:
                    try:
                        conn.close()
                    except OSError:
                        pass
                    conn = None
                connected_target = None

            if target is None:
                self.target_changed.wait(0.25)
                self.target_changed.clear()
                continue

            if conn is None:
                self._publish_status("CONNECTING", f"{target[0]}:{target[1]}")
                try:
                    conn = socket.create_connection(target, timeout=3.0)
                    connected_target = target
                    self._publish_status("CONNECTED", f"{target[0]}:{target[1]}")
                except OSError as exc:
                    self._publish_status("RETRYING", str(exc))
                    self.stop_event.wait(self.reconnect_sec)
                    continue

            try:
                packet = self.outgoing.get(timeout=0.25)
            except queue.Empty:
                continue
            with self.lock:
                current_target = (self.host, self.port) if self.host and self.port else None
            if current_target != connected_target:
                continue

            try:
                # CRLF is required by TCP Read configured in CRLF mode in LabVIEW.
                payload = (json.dumps(packet, allow_nan=False, separators=(",", ":")) + "\r\n")
                conn.sendall(payload.encode("utf-8"))
                if packet["target_station"] != last_logged_station:
                    self.get_logger().info(
                        "Đã gửi LabVIEW: "
                        + payload.rstrip("\r\n")
                    )
                    last_logged_station = packet["target_station"]
            except (OSError, ValueError) as exc:
                self._publish_status("RETRYING", str(exc))
                try:
                    conn.close()
                except OSError:
                    pass
                conn = None
                connected_target = None
                self.stop_event.wait(self.reconnect_sec)

        if conn:
            try:
                conn.close()
            except OSError:
                pass

    def destroy_node(self):
        self.stop_event.set()
        self.target_changed.set()
        self.worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    import rclpy

    rclpy.init(args=args)
    node = LabviewTcpSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # ros2 launch may already have shut the context down on Ctrl+C.
        if rclpy.ok():
            rclpy.shutdown()
