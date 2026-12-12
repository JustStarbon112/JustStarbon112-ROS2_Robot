#!/usr/bin/env python3
"""Kiểm sức khoẻ cảm biến + bộ lọc khi chạy SLAM/Nav2 — CHỈ ĐỌC.

    python3 scripts/sensor_health.py        # ghi 40 s; trong lúc đó lái robot đi thẳng + quay vài vòng

Đo: tần số, khe lớn nhất, trễ timestamp của LiDAR/IMU/odom/EKF; so tốc độ quay IMU với odometry encoder (trượt bánh / sai cực tính);
TF map→odom (SLAM/AMCL sửa trôi bao nhiêu). In bảng ĐẠT / CẦN XEM.
"""
import math
import os
import statistics
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
os.environ.setdefault("ROS_DOMAIN_ID", "17")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "0")
os.environ.setdefault("ROS_DISCOVERY_SERVER", "10.200.0.1:11812")
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(REPO / "tools/fastdds/laptop.xml"))
os.environ.pop("ROS_SUPER_CLIENT", None)

import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Imu, LaserScan  # noqa: E402

# topic: (kiểu, tần số tối thiểu mong đợi)
TOPICS = {
    "/scan/local": (LaserScan, 5.0), "/imu/data_raw": (Imu, 20.0), "/imu/data": (Imu, 20.0), "/imu/ekf": (Imu, 20.0),
    "/odom_raw": (Odometry, 15.0), "/odom": (Odometry, 15.0),
}


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(seconds: float = 40.0) -> int:
    rclpy.init()
    node = rclpy.create_node("sensor_health")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    rec = {t: [] for t in TOPICS}
    wz = {"imu": [], "odom": []}
    corr = []

    def cb(topic):
        def f(m):
            now = time.time()
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            rec[topic].append((time.monotonic(), now - st))
            if topic == "/imu/ekf":
                wz["imu"].append((time.monotonic(), m.angular_velocity.z))
            elif topic == "/odom_raw":
                wz["odom"].append((time.monotonic(), m.twist.twist.angular.z))
        return f
    for t, (ty, _) in TOPICS.items():
        node.create_subscription(ty, t, cb(t), qos_profile_sensor_data)
    print(f"Ghi {seconds:.0f} s — lái robot đi thẳng rồi quay tại chỗ vài vòng …", flush=True)
    t0, last_tf = time.monotonic(), 0.0
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.02)
        if time.monotonic() - last_tf > 0.5:
            last_tf = time.monotonic()
            try:
                tf = buf.lookup_transform("map", "odom", Time())
                corr.append((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)))
            except Exception:  # noqa: BLE001
                pass
    print("\nTopic                 Hz    mong đợi  khe max   trễ TB / max      kết luận")
    bad = 0
    for t, (_, want) in TOPICS.items():
        v = rec[t]
        if not v:
            print(f"{t:20}   —       ≥{want:<4}    —        —                 KHÔNG CÓ DỮ LIỆU")
            bad += 1
            continue
        ts = [a for a, _ in v]
        gaps = [b - a for a, b in zip(ts, ts[1:])] or [0]
        lat = [d for _, d in v]
        hz = len(v) / seconds
        ok = hz >= want and max(gaps) < 0.5 and statistics.mean(lat) < 0.25
        bad += not ok
        print(f"{t:20} {hz:5.1f}    ≥{want:<4}    {max(gaps):5.2f}s   {statistics.mean(lat)*1000:5.0f} / {max(lat)*1000:5.0f} ms   "
              + ("ĐẠT" if ok else "CẦN XEM"))
    # IMU vs encoder yaw rate (khi đang quay)
    pairs = []
    for t, w in wz["odom"]:
        near = min(wz["imu"], key=lambda p: abs(p[0] - t), default=None)
        if near and abs(near[0] - t) < 0.1 and abs(near[1]) > 0.2:
            pairs.append((w, near[1]))
    if pairs:
        ratio = statistics.median(o / i for o, i in pairs if abs(i) > 1e-3)
        sign_ok = all(o * i > 0 for o, i in pairs if abs(o) > 0.1)
        print(f"\nQuay: odometry/IMU = {ratio:.2f} ({len(pairs)} mẫu) — 1.00 là khớp; < 0.9 bánh trượt khi quay; dấu {'đúng' if sign_ok else 'NGƯỢC (kiểm cực tính)'}")
    else:
        print("\nQuay: chưa có đoạn quay (> 0.2 rad/s) để so IMU với encoder")
    if len(corr) >= 2:
        dx = math.hypot(corr[-1][0] - corr[0][0], corr[-1][1] - corr[0][1])
        dyaw = math.degrees(abs(corr[-1][2] - corr[0][2]))
        print(f"map→odom (SLAM/AMCL sửa trôi odometry) trong {seconds:.0f} s: {dx*100:.1f} cm, {dyaw:.1f}° — càng nhỏ odometry càng tốt")
    else:
        print("map→odom: chưa có (SLAM/AMCL chưa chạy)")
    print(f"\nTổng: {'ĐẠT' if bad == 0 else f'{bad} mục cần xem'}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(float(sys.argv[1]) if len(sys.argv) > 1 else 40.0))
