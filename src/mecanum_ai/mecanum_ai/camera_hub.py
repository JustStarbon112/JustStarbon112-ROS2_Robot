"""camera_hub — mở ĐÚNG MỘT kết nối MJPEG tới Pi rồi phát lại cục bộ trên laptop.

Pi (ustreamer :8080) ──1 luồng──► hub ──► http://127.0.0.1:8090/stream   (dashboard)
                                      └──► http://127.0.0.1:8090/snapshot (depth_3d_node)

Nhờ vậy bật thêm xử lý 3D không làm Pi gửi thêm luồng video (băng thông Wi-Fi không tăng).
Không dùng ROS/DDS (luật 2). Không có client nào trong ``idle_disconnect_s`` giây thì tự
ngắt kết nối tới Pi.

Header của /snapshot: ``X-Frame-Seq``, ``X-Frame-Received`` (giờ laptop nhận frame, epoch s).
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

BOUNDARY = "mecanumhubframe"


def default_upstream_url() -> str:
    """Giống dashboard.default_camera_stream_url: env, rồi gateway Windows của WSL (portproxy)."""
    for key in ("MECANUM_CAMERA_UPSTREAM", "MECANUM_PI_CAMERA_URL"):
        v = os.environ.get(key, "").strip()
        if v:
            return v
    try:
        out = subprocess.run(["ip", "-4", "route", "show", "default"], capture_output=True,
                             text=True, timeout=1.0, check=False).stdout.split()
        if "via" in out:
            return f"http://{out[out.index('via') + 1]}:8080/stream"
    except (OSError, subprocess.SubprocessError, IndexError):
        pass
    return "http://192.168.137.67:8080/stream"


def route_uses_tun0(url: str) -> bool:
    host = urlsplit(url).hostname or ""
    try:
        addr = socket.gethostbyname(host)
        out = subprocess.run(["ip", "-4", "route", "get", addr], capture_output=True, text=True,
                             timeout=1.0, check=False).stdout.split()
    except (OSError, subprocess.SubprocessError):
        return False
    return any(t == "dev" and out[i + 1] == "tun0" for i, t in enumerate(out[:-1]))


class FrameStore:
    """Một khe frame mới nhất + Condition để client stream chờ frame mới."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg: bytes = b""
        self.seq = 0
        self.received = 0.0
        self.last_client = time.monotonic()
        self.upstream_connected = False
        self.upstream_error = ""
        self.frames_in = 0
        self.bytes_in = 0

    def put(self, jpeg: bytes):
        with self.cond:
            self.jpeg = jpeg
            self.seq += 1
            self.received = time.time()
            self.frames_in += 1
            self.bytes_in += len(jpeg)
            self.cond.notify_all()

    def touch(self):
        self.last_client = time.monotonic()


def read_mjpeg(response, store: FrameStore, stop: threading.Event, idle_s: float):
    boundary = response.headers.get_boundary()
    if not boundary:
        raise ValueError("upstream không phải multipart MJPEG")
    marker = b"--" + boundary.encode()
    while not stop.is_set():
        if time.monotonic() - store.last_client > idle_s:
            return  # không ai dùng → ngắt để Pi khỏi gửi
        line = response.readline()
        if not line:
            raise ConnectionError("upstream đóng kết nối")
        if not line.strip().startswith(marker):
            continue
        length = None
        while True:
            h = response.readline()
            if not h or h in (b"\r\n", b"\n"):
                break
            k, _, v = h.decode("latin-1").partition(":")
            if k.strip().lower() == "content-length":
                length = int(v.strip())
        if length is None or length <= 0 or length > 4_000_000:
            continue
        data = response.read(length)
        if len(data) == length:
            store.put(data)


def upstream_loop(url: str, store: FrameStore, stop: threading.Event, idle_s: float):
    while not stop.is_set():
        if time.monotonic() - store.last_client > idle_s:
            store.upstream_connected = False
            time.sleep(0.2)
            continue
        try:
            if route_uses_tun0(url):
                raise OSError("route tới camera đi qua tun0 — video không được đi tunnel")
            with urlopen(Request(url, headers={"User-Agent": "mecanum-camera-hub"}), timeout=5.0) as r:
                store.upstream_connected, store.upstream_error = True, ""
                read_mjpeg(r, store, stop, idle_s)
        except Exception as exc:  # noqa: BLE001 — luôn thử lại
            store.upstream_error = str(exc)[:200]
            time.sleep(1.0)
        finally:
            store.upstream_connected = False


def make_handler(store: FrameStore, started: float):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *args):  # im lặng
            pass

        def do_GET(self):
            store.touch()
            path = self.path.split("?", 1)[0]
            try:
                self.route(path)
            except (BrokenPipeError, ConnectionResetError):
                pass   # client (timeout 1 s) đã đóng — không in traceback (log 2026-11-17)

        def route(self, path):
            if path == "/snapshot":
                # Chờ < timeout 1 s của depth_3d/scene_perception: 503 phải tới trước khi client bỏ đi.
                deadline = time.monotonic() + 0.8
                with store.cond:
                    while not store.jpeg and time.monotonic() < deadline:
                        store.cond.wait(0.2)
                    jpeg, seq, recv = store.jpeg, store.seq, store.received
                if not jpeg:
                    # Dòng trạng thái HTTP phải là latin-1 ⇒ reason ASCII; giải thích tiếng Việt nằm trong body
                    # (trước: send_error(503, "chưa có frame") ném UnicodeEncodeError, client nhận kết nối đứt).
                    self.send_error(503, "No frame yet",
                                    f"Chưa có frame từ Pi. Upstream: {store.upstream_error or 'đang kết nối'}")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("X-Frame-Seq", str(seq))
                self.send_header("X-Frame-Received", f"{recv:.6f}")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            elif path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", f"multipart/x-mixed-replace;boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = 0
                try:
                    while True:
                        with store.cond:
                            store.cond.wait_for(lambda: store.seq != last, timeout=2.0)
                            jpeg, last = store.jpeg, store.seq
                        store.touch()
                        if not jpeg:
                            continue
                        self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                                         f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            elif path == "/state":
                body = json.dumps({
                    "upstream_connected": store.upstream_connected,
                    "upstream_error": store.upstream_error, "seq": store.seq,
                    "frame_age_s": round(time.time() - store.received, 3) if store.received else None,
                    "fps_avg": round(store.frames_in / max(1e-3, time.monotonic() - started), 2),
                    "kbps_in_avg": round(store.bytes_in * 8 / 1000 / max(1e-3, time.monotonic() - started), 1),
                }).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)
    return Handler


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--upstream", default=None, help="URL MJPEG của Pi (mặc định tự dò như dashboard)")
    p.add_argument("--port", type=int, default=int(os.environ.get("MECANUM_CAMERA_HUB_PORT", "8090")))
    p.add_argument("--idle-disconnect-s", type=float, default=10.0)
    args, _ros = p.parse_known_args(argv)
    url = args.upstream or default_upstream_url()
    store = FrameStore()
    stop = threading.Event()
    threading.Thread(target=upstream_loop, args=(url, store, stop, args.idle_disconnect_s), daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(store, time.monotonic()))
    server.daemon_threads = True
    print(f"[camera_hub] {url} → http://127.0.0.1:{args.port}/stream | /snapshot | /state", flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
