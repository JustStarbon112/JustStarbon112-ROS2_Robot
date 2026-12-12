"""Khung "AI đang thấy gì" cho tab Trợ lý AI (ADR-037): ĐÚNG ảnh đầu vào YOLO sau tiền xử lý, qua HTTP cục bộ.

``scene_perception`` đưa vào đây ảnh đã qua: (tăng sáng nếu tối) → letterbox 640×640 viền xám 114 — chính là ảnh YOLO nhận.
Phục vụ ``http://127.0.0.1:8092/yolo`` (MJPEG multipart có Content-Length, giống camera_hub) và ``/yolo.jpg``. Ảnh KHÔNG qua DDS
(luật 2). Chỉ mã hoá JPEG khi có người xem trong 3 s gần nhất ⇒ không tốn CPU khi tab AI đóng. Hộp/nhãn tiếng Việt do dashboard
vẽ bằng Qt từ ``/scene`` (OpenCV không vẽ được chữ có dấu).
"""
from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

BOUNDARY = "yoloframe"


class YoloPreview:
    def __init__(self, host: str = "127.0.0.1", port: int = 8092, quality: int = 80):
        self.host, self.port, self.quality = host, int(port), int(quality)
        self.cond = threading.Condition()
        self.jpeg: bytes | None = None
        self.seq = 0
        self.last_client = 0.0
        self.server: ThreadingHTTPServer | None = None

    # ------------------------------------------------------------------ phía node
    def wanted(self) -> bool:
        return time.monotonic() - self.last_client < 3.0

    def update(self, letterboxed_bgr: np.ndarray) -> None:
        if not self.wanted():
            return
        ok, buf = cv2.imencode(".jpg", letterboxed_bgr, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        with self.cond:
            self.jpeg, self.seq = buf.tobytes(), self.seq + 1
            self.cond.notify_all()

    # ------------------------------------------------------------------ HTTP
    def start(self) -> None:
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_a):  # noqa: D401 — im lặng
                pass

            def do_GET(self):  # noqa: N802
                preview.last_client = time.monotonic()
                if self.path.startswith("/yolo.jpg"):
                    with preview.cond:
                        preview.cond.wait_for(lambda: preview.jpeg is not None, timeout=2.0)
                        data = preview.jpeg
                    if data is None:
                        self.send_error(503, "chưa có khung YOLO")
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if not self.path.startswith("/yolo"):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                seen = -1
                try:
                    while True:
                        with preview.cond:
                            preview.cond.wait_for(lambda: preview.seq != seen, timeout=1.0)
                            data, seq = preview.jpeg, preview.seq
                        preview.last_client = time.monotonic()
                        if data is None or seq == seen:
                            continue
                        seen = seq
                        self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(data)}\r\n\r\n"
                                         .encode() + data + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    return

        self.server = ThreadingHTTPServer((self.host, self.port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self) -> None:
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()
