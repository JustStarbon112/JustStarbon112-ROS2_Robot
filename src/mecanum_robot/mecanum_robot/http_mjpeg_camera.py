"""Small, reconnecting MJPEG client for the dashboard's direct Wi-Fi media path.

This deliberately does not use ROS/DDS. The blocking HTTP read runs in its own
QThread and a one-frame mailbox prevents a slow GUI from queueing stale frames.
"""

import threading
import socket
import subprocess
import time
from urllib.parse import urlsplit
from urllib.error import URLError
from urllib.request import Request, urlopen

from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QImage


class HttpMjpegCamera(QThread):
    status_changed = pyqtSignal(str, bool)

    MAX_FRAME_BYTES = 4 * 1024 * 1024
    CONNECT_TIMEOUT_S = 3.0

    def __init__(self, url: str, parent=None):
        super().__init__(parent)
        self.url = str(url).strip()
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._shared_latest_frame = None
        self._frame_sequence = 0
        self._frame_received_wall_s = 0.0
        self._frame_received_monotonic = 0.0

    def latest_frame_snapshot(self):
        """Return a non-consuming, independent snapshot for secondary readers.

        The dashboard keeps using ``take_latest_frame``. Fusion reads this
        mailbox without opening another HTTP stream or stealing UI frames.
        Timestamps describe laptop receipt, not camera exposure time.
        """
        with self._frame_lock:
            if self._shared_latest_frame is None:
                return None
            return (
                self._shared_latest_frame.copy(),
                self._frame_sequence,
                self._frame_received_wall_s,
                self._frame_received_monotonic,
            )

    def take_latest_frame(self):
        with self._frame_lock:
            frame = self._latest_frame
            self._latest_frame = None
        return frame

    def _set_status(self, message: str, connected: bool) -> None:
        self.status_changed.emit(message, connected)

    def _wait_before_retry(self) -> None:
        # Keep shutdown responsive without blocking the GUI on a network wait.
        for _ in range(10):
            if self.isInterruptionRequested():
                return
            self.msleep(100)

    def _require_non_tunnel_route(self) -> None:
        host = urlsplit(self.url).hostname
        if not host:
            raise ValueError("URL camera thiếu địa chỉ máy chủ")
        try:
            address = socket.gethostbyname(host)
        except OSError as exc:
            raise OSError(f"Không phân giải được máy chủ camera {host}") from exc
        try:
            route = subprocess.run(
                ["ip", "-4", "route", "get", address],
                capture_output=True,
                text=True,
                timeout=1.0,
                check=False,
            )
        except subprocess.SubprocessError as exc:
            raise OSError("Không đọc được route tới camera") from exc
        if route.returncode != 0:
            raise OSError(f"Không xác định được route tới camera {address}")
        route_tokens = route.stdout.split()
        if any(
            token == "dev" and route_tokens[index + 1] == "tun0"
            for index, token in enumerate(route_tokens[:-1])
        ):
            raise OSError(
                "route tới camera vẫn qua tun0; cài script tunnel để video đi Wi‑Fi trực tiếp"
            )

    @staticmethod
    def _read_headers(response) -> dict:
        headers = {}
        while True:
            line = response.readline()
            if not line:
                raise EOFError("Luồng MJPEG đã đóng")
            if line in (b"\r\n", b"\n"):
                return headers
            key, separator, value = line.decode("latin-1").partition(":")
            if separator:
                headers[key.strip().lower()] = value.strip()

    def run(self) -> None:
        if not self.url.lower().startswith("http://"):
            self._set_status("URL camera phải bắt đầu bằng http://", False)
            return

        was_connected = False
        while not self.isInterruptionRequested():
            try:
                self._require_non_tunnel_route()
                request = Request(self.url, headers={"User-Agent": "MecanumDashboard/1.0"})
                with urlopen(request, timeout=self.CONNECT_TIMEOUT_S) as response:
                    content_type = response.headers.get("Content-Type", "")
                    boundary = response.headers.get_boundary()
                    if not content_type.lower().startswith("multipart/") or not boundary:
                        raise ValueError("Server không trả luồng MJPEG multipart")
                    boundary_line = b"--" + boundary.encode("ascii", errors="strict")
                    was_connected = False
                    while not self.isInterruptionRequested():
                        line = response.readline()
                        if not line:
                            raise EOFError("Luồng MJPEG đã kết thúc")
                        if not line.strip().startswith(boundary_line):
                            continue
                        headers = self._read_headers(response)
                        try:
                            frame_size = int(headers["content-length"])
                        except (KeyError, ValueError) as exc:
                            raise ValueError("Frame MJPEG thiếu Content-Length") from exc
                        if frame_size <= 0 or frame_size > self.MAX_FRAME_BYTES:
                            raise ValueError(f"Kích thước frame không hợp lệ: {frame_size}")
                        jpeg = response.read(frame_size)
                        if len(jpeg) != frame_size:
                            raise EOFError("Frame MJPEG bị cắt giữa chừng")
                        image = QImage.fromData(jpeg, "JPEG")
                        if image.isNull():
                            continue
                        with self._frame_lock:
                            self._latest_frame = image
                            self._shared_latest_frame = image
                            self._frame_sequence += 1
                            self._frame_received_wall_s = time.time()
                            self._frame_received_monotonic = time.monotonic()
                        if not was_connected:
                            self._set_status("Đang nhận video trực tiếp qua Wi‑Fi", True)
                            was_connected = True
            except (OSError, URLError, EOFError, ValueError) as exc:
                if not self.isInterruptionRequested():
                    detail = str(exc).strip() or exc.__class__.__name__
                    self._set_status(f"Camera chưa kết nối: {detail}", False)
                    self._wait_before_retry()
