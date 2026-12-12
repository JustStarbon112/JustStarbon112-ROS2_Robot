#!/usr/bin/env python3
"""Đo độ lệch đồng hồ Pi so với laptop qua MỘT phiên ssh giữ sẵn (RTT ~5 ms ⇒ sai số < 3 ms).

Đo 2026-11-18: Pi nhanh hơn +100–137 ms dù timesyncd báo "synced" (chronyd laptop phát giờ khác đồng hồ WSL).
Ngưỡng: |lệch| < 20 ms tốt; 20–50 ms theo dõi; > 50 ms cần sửa (scripts/configure_robot_time_sync.sh --fix-laptop-chrony).
"""
import os
import subprocess
import sys
import time

host = os.environ.get("MECANUM_PI_HOST", "quan@10.200.0.2")
proc = subprocess.Popen(["ssh", host, "while read l; do date +%s.%N; done"], stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, text=True, bufsize=1)
time.sleep(1.5)
samples = []
for _ in range(25):
    t0 = time.time()
    proc.stdin.write("x\n")
    proc.stdin.flush()
    pi = float(proc.stdout.readline())
    t1 = time.time()
    samples.append((t1 - t0, pi - (t0 + t1) / 2))
    time.sleep(0.04)
proc.kill()
samples.sort()
rtt, offset = samples[0]
offset_ms = offset * 1000
level = "TỐT" if abs(offset_ms) < 20 else ("THEO DÕI" if abs(offset_ms) < 50 else "CẦN SỬA")
print(f"Pi - laptop = {offset_ms:+.1f} ms (RTT tốt nhất {rtt * 1000:.1f} ms) ⇒ {level}")
sys.exit(0 if abs(offset_ms) < 50 else 1)
