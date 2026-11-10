#!/usr/bin/env python3
"""Drive the Mecanum robot straight and normalize per-wheel encoder data.

What "normalize" means here (straight-line calibration):
  1) Direction alignment  : all four wheels must count the same sign for a
     straight forward move (ENCDIR tells ESP32 which way each encoder turns).
  2) Magnitude alignment  : each wheel's travelled distance is rescaled so
     all four agree (a per-wheel confidence/trim factor = median/|d_i|).

Usage:
  ros2 run mecanum_robot ... no, standalone via `python3 scripts/xxx.py`

Two modes:
  * --offline   : use the numbers you paste in (default: your screenshot).
  * online      : when ROS2 + robot are up; drives the robot, subscribes
                  /robot/esp32/telemetry for a straight run, then normalizes.
"""

import argparse
import json
import math
import statistics
import sys
import threading
import time

WHEEL_NAMES = ("FL", "FR", "RL", "RR")


def normalize(counts, wheel_m):
    """Return (dir_signs, scale_factors, normalized_counts, normalized_m)."""
    abs_counts = [abs(v) for v in counts]
    abs_m = [abs(v) for v in wheel_m]
    if not abs_counts or any(v <= 0 for v in abs_counts):
        raise SystemExit("Cần dữ liệu encoder khác 0, có chuyển động thật để chuẩn hóa.")
    ref_counts = statistics.median(abs_counts)
    ref_m = statistics.median(abs_m)
    dir_signs = [1 if c >= 0 else -1 for c in counts]
    # majority direction wins; wheels with the opposite sign need ENCDIR flip
    positive = sum(1 for d in dir_signs if d > 0)
    dominant = 1 if positive >= 2 else -1
    enclink_sign = [1 if d == dominant else -1 for d in dir_signs]
    scale = [ref_m / m if m > 0 else 1.0 for m in abs_m]
    normalized_counts = [c * d * s for c, d, s in zip(counts, dir_signs, scale)]
    normalized_m = [m if True else m for m in abs_m]  # per-wheel after factor
    normalized_m = [ref_m for _ in abs_m]
    return dir_signs, dominant, enclink_sign, scale, normalized_counts, normalized_m


def drive_straight():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    samples = []

    class ECollector(Node):
        def __init__(self):
            super().__init__("encoder_calibrator")
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.pub = self.create_publisher(String, "/robot/command", 10)
            self.sub = self.create_subscription(String, "/robot/esp32/telemetry", self.on_msg, sensor)

        def on_msg(self, msg):
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            if "encoder_count" in data and "wheel_m" in data:
                samples.append((data["encoder_count"], data["wheel_m"]))

        def send(self, text):
            m = String(); m.data = json.dumps({"target": "both", "command": text}); self.pub.publish(m)

    rclpy.init()
    node = ECollector()
    t0 = time.monotonic()
    node.send("MODE,MANUAL"); time.sleep(0.5)
    print("[CAL] Cho lệnh WHEELRPM=20 trong 3s; robot cần được kê bánh khỏi mặt đất/không bị vướng.")
    t = time.monotonic()
    while time.monotonic() - t < 3.0:
        node.send("WHEELRPM,MANUAL,20,20,20,20")
        time.sleep(0.2)
    node.send("STOP")
    time.sleep(1.0)
    rclpy.shutdown()
    if not samples:
        raise SystemExit("Không thu được telemetry ESP32. Kiểm tra gateway + thiết bị.")
    counts_start, m_start = samples[0]
    counts_end, m_end = samples[-1]
    counts = [abs(e) - abs(s) * 0 for s, e in zip(counts_start, counts_end)]
    wheel_m = [e - s for s, e in zip(m_start, m_end)]
    counts = [e - s for s, e in zip(counts_start, counts_end)]
    return counts, wheel_m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--counts", type=float, nargs=4, default=[-8643, 8635, -8398, 8683],
                    help="encoder_count FL FR RL RR từ screenshot của bạn")
    ap.add_argument("--meters", type=float, nargs=4, default=[-3.9495, 3.9458, -3.8375, 3.9678],
                    help="quãng đường wheel_m FL FR RL RR từ screenshot")
    ap.add_argument("--online", action="store_true", help="Lái robot đi thẳng rồi thu dữ liệu thật")
    args = ap.parse_args()

    if args.online:
        counts, meters = drive_straight()
    else:
        counts, meters = args.counts, args.meters

    dir_signs, dominant, enclink_sign, scale, norm_counts, norm_m = normalize(counts, meters)

    print("\n========== DỮ LIỆU GỐC (FL/FR/RL/RR) ==========")
    for i, name in enumerate(WHEEL_NAMES):
        print(f"{name:>2}: count={counts[i]:>8.0f}  distance={meters[i]:>8.4f} m")

    print("\n========== PHÁT HIỆN CHẾ ĐỘ QUỸ ĐẠO THẲNG ==========")
    print("Hướng encoder thống nhất mục tiêu: [1, 1, 1, 1] (toàn bộ cùng chiều tiến)")
    print("Lệnh ENCDIR cần đặt:  ENCDIR," + ",".join(map(str, enclink_sign)))
    print("  (FL âm & RL âm ⇒ đổi ENCDIR về -1 cho FL/RL để cùng chiều +)")
    print("\nHệ số chuẩn hóa độ dài riêng cho từng bánh (median / |d_i|):")
    for i, name in enumerate(WHEEL_NAMES):
        print(f"  {name}: scale = {scale[i]:.6f}")

    print("\n========== DỮ LIỆU SAU CHUẨN HÓA (đồng nhất chiều & độ dài) ==========")
    for i, name in enumerate(WHEEL_NAMES):
        print(f"{name:>2}: count≈{norm_counts[i]:>8.0f}  distance≈{norm_m[i]:>8.4f} m")
    print("\nHướng dẫn: chạy lại robot, sau đó gửi `ENCDIR," + ",".join(map(str, enclink_sign)) +
          "` để làm đồng chiều tham chiếu, rồi dùng hệ số scale để hiệu chỉnh odometry từng bánh.")


if __name__ == "__main__":
    main()
