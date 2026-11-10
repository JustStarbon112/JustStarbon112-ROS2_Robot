#!/usr/bin/env python3
"""Telemetry-only TCP adapter between the robot and the LabVIEW HMI.

It never generates AI objects and never sends navigation goals. The script
listens for robot telemetry on TCP 5002 (directly or via the Pi:5003 forwarder)
and connects as a TCP client to the LabVIEW VI server at 127.0.0.1:5000.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import socket
import threading
from datetime import datetime
from pathlib import Path


FIELDS = [
    "received_at", "robot_time_s", "route_id", "status", "goal_label", "reached",
    "indicator_on", "indicator_label", "map_pose_valid", "map_x", "map_y", "map_yaw",
    "odom_twist_valid", "vx", "vy", "wz", "goal_x", "goal_y", "result", "detail",
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen-host", default="0.0.0.0", help="TCP telemetry bind address")
    parser.add_argument("--telemetry-port", type=int, default=5002)
    parser.add_argument("--labview-host", default="127.0.0.1", help="máy chạy VI có TCP listener")
    parser.add_argument("--labview-port", type=int, default=5000)
    parser.add_argument("--csv-dir", default=os.environ.get("LABVIEW_CSV_DIR", ""))
    args = parser.parse_args()

    csv_dir = Path(args.csv_dir).expanduser() if args.csv_dir else (
        Path.home() / "Documents" / "labview_robot_logs" if os.name == "nt"
        else Path.home() / "log_ai_vision"
    )
    csv_dir.mkdir(parents=True, exist_ok=True)
    csv_path = csv_dir / "robot_motion.csv"
    csv_file = csv_path.open("a", newline="", encoding="utf-8-sig")
    writer = csv.DictWriter(csv_file, fieldnames=FIELDS, extrasaction="ignore")
    if csv_file.tell() == 0:
        writer.writeheader()
        csv_file.flush()
    csv_lock = threading.Lock()
    vi_lock = threading.Lock()
    vi_send_lock = threading.Lock()
    vi_socket = None
    stop = threading.Event()

    def forward(event: dict) -> None:
        nonlocal vi_socket
        wire = (json.dumps(event, ensure_ascii=False, separators=(",", ":")) + "\r\n").encode("utf-8")
        with vi_send_lock:
            with vi_lock:
                client = vi_socket
            if client is None:
                return
            try:
                client.sendall(wire)
            except OSError as exc:
                with vi_lock:
                    if vi_socket is client:
                        vi_socket = None
                try:
                    client.close()
                except OSError:
                    pass
                print(f"[-] Mất kết nối LabVIEW: {exc}; sẽ tự kết nối lại", flush=True)

    def connect_labview() -> None:
        nonlocal vi_socket
        while not stop.is_set():
            with vi_lock:
                connected = vi_socket is not None
            if connected:
                stop.wait(1)
                continue
            try:
                conn = socket.create_connection((args.labview_host, args.labview_port), timeout=3)
                conn.settimeout(None)
                with vi_lock:
                    if stop.is_set():
                        conn.close()
                        return
                    vi_socket = conn
                print(f"[+] LabVIEW VI: đã kết nối {args.labview_host}:{args.labview_port}", flush=True)
            except OSError as exc:
                print(f"[-] Chưa kết nối được LabVIEW {args.labview_host}:{args.labview_port}: {exc}; thử lại sau 3 giây", flush=True)
                stop.wait(3)

    def log_and_forward(event: dict) -> None:
        row = {key: event.get(key, "") for key in FIELDS}
        row["received_at"] = datetime.now().isoformat(timespec="milliseconds")
        with csv_lock:
            writer.writerow(row)
            csv_file.flush()
        forward(event)
        label = event.get("goal_label", event.get("indicator_label", ""))
        print(f"[robot] route={event.get('route_id', '')} status={event.get('status', '')} goal={label} "
              f"reached={event.get('reached', False)} map=({event.get('map_x')},{event.get('map_y')}) "
              f"v=({event.get('vx')},{event.get('vy')},{event.get('wz')})", flush=True)

    def read_robot(connection: socket.socket, address) -> None:
        buffer = b""
        print(f"[+] Robot telemetry kết nối từ {address[0]}:{address[1]}", flush=True)
        with connection:
            while not stop.is_set():
                try:
                    chunk = connection.recv(8192)
                except OSError:
                    break
                if not chunk:
                    break
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    if not raw.strip():
                        continue
                    try:
                        event = json.loads(raw.decode("utf-8", "replace"))
                    except json.JSONDecodeError:
                        print("[!] Bỏ dòng telemetry không phải JSON", flush=True)
                        continue
                    if isinstance(event, dict) and event.get("type") == "robot_status":
                        log_and_forward(event)
        print(f"[-] Robot telemetry ngắt {address[0]}:{address[1]}", flush=True)

    def accept_loop(server: socket.socket) -> None:
        while not stop.is_set():
            try:
                conn, address = server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            threading.Thread(target=read_robot, args=(conn, address), daemon=True).start()

    telemetry = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    telemetry.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    telemetry.bind((args.listen_host, args.telemetry_port))
    telemetry.listen(8)
    telemetry.settimeout(0.5)

    threads = [
        threading.Thread(target=accept_loop, args=(telemetry,), daemon=True),
        threading.Thread(target=connect_labview, daemon=True),
    ]
    for thread in threads:
        thread.start()
    print(f"[+] Telemetry robot: {args.listen_host}:{args.telemetry_port}", flush=True)
    print(f"[*] Kết nối tới LabVIEW TCP server: {args.labview_host}:{args.labview_port}", flush=True)
    print(f"[+] CSV: {csv_path}", flush=True)
    print("[*] Chỉ nhận/ghi/chuyển telemetry; không phát sinh AI job hay Nav2 goal.", flush=True)
    try:
        while True:
            stop.wait(1)
    except KeyboardInterrupt:
        print("\n[*] Dừng telemetry adapter", flush=True)
    finally:
        stop.set()
        telemetry.close()
        with vi_lock:
            old_client, vi_socket = vi_socket, None
        if old_client:
            try:
                old_client.close()
            except OSError:
                pass
        csv_file.close()


if __name__ == "__main__":
    main()
