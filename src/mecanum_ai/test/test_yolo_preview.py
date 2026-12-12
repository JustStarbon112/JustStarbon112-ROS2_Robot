"""Khung YOLO qua HTTP cục bộ (ADR-037): chỉ mã hoá khi có người xem; /yolo.jpg và MJPEG có Content-Length."""
import socket
import time
import urllib.request

import numpy as np

from mecanum_ai.yolo_preview import YoloPreview


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_preview_serves_only_when_watched():
    pv = YoloPreview(port=_free_port())
    pv.start()
    try:
        frame = np.full((640, 640, 3), 114, np.uint8)
        pv.update(frame)
        assert pv.jpeg is None                                     # chưa ai xem ⇒ không mã hoá
        pv.last_client = time.monotonic()
        pv.update(frame)
        data = urllib.request.urlopen(f"http://127.0.0.1:{pv.port}/yolo.jpg", timeout=3).read()
        assert data[:2] == b"\xff\xd8"
        with urllib.request.urlopen(f"http://127.0.0.1:{pv.port}/yolo", timeout=3) as r:
            assert r.headers.get_content_type().startswith("multipart/")
            head = r.read(200)
            assert b"Content-Length:" in head and b"--yoloframe" in head
    finally:
        pv.close()
