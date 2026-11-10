#!/usr/bin/env python3
"""Do độ trễ & độ ổn định đường truyền serial ESP32/STM32 trên Raspberry Pi.

Chạy BÊN TRONG container gateway (nơi có ROS 2 + serial):

    docker exec -it mecanum_hardware_gateway bash -lc \\
      "source /opt/ros/humble/setup.bash && python3 /robot_ws/measure_serial_latency.py"

Nó đo 2 thứ:
  1. PASSIVE (mặc định): jitter giữa các frame telemetry -> lộ ra serial đang
     bị bão hòa (frame lớn + baud thấp = period không đều, nhiều frame trễ).
  2. ACTIVE (--roundtrip): gửi GETCFG -> đo thời gian ra lệnh tới khi STM32
     trả telemetry. Đây là latency LỆNH THẬT của đường điều khiển.

Không điều khiển động cơ; GETCFG chỉ ép STM32 gửi sớm 1 frame telemetry.
"""

import argparse
import json
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def qos_best_effort():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def qos_reliable():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class SerialLatencyProbe(Node):
    def __init__(self, baud: int):
        super().__init__("serial_latency_probe")
        self.baud = baud
        self.stm_arrivals = []
        self.esp_arrivals = []
        self.stm_sizes = []
        self.esp_sizes = []
        self.create_subscription(
            String, "/robot/bridge/stm32/rx", self._on_stm, qos_best_effort()
        )
        self.create_subscription(
            String, "/robot/bridge/esp32/rx", self._on_esp, qos_best_effort()
        )
        self.stm_pub = self.create_publisher(
            String, "/robot/bridge/stm32/tx", qos_reliable()
        )

    def _on_stm(self, msg):
        self.stm_arrivals.append(time.monotonic())
        self.stm_sizes.append(len(msg.data))

    def _on_esp(self, msg):
        self.esp_arrivals.append(time.monotonic())
        self.esp_sizes.append(len(msg.data))


def stats(name, arrivals, sizes, baud, expected_hz):
    if len(arrivals) < 5:
        print(f"{name}: khong du du lieu ({len(arrivals)} frame)")
        return
    gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
    avg_gap = statistics.mean(gaps)
    jitter = statistics.pstdev(gaps)
    avg_size = statistics.mean(sizes)
    max_size = max(sizes)
    tx_ms = avg_size * 10.0 / baud * 1000.0
    util = tx_ms / (1000.0 / expected_hz) * 100.0
    print(f"\n=== {name} @ {baud} baud ===")
    print(f"  frame       : {len(arrivals)} nhan, avg={avg_size:.0f}B max={max_size}B")
    print(f"  period      : avg={avg_gap*1000:.1f}ms  (ky vong {1000/expected_hz:.0f}ms)")
    print(f"  jitter(σ)   : {jitter*1000:.2f}ms  -> {'ON' if jitter*1000>2 else 'tot'}")
    print(f"  TX 1 frame  : {tx_ms:.1f}ms  (line dung {util:.0f}%)"
          + ("  << BAO HOA" if util > 70 else ""))
    if util > 70:
        print("  => Serial bi bao hoa: frame qua lon so voi baud. Tang baud giam frame.")
    if jitter * 1000 > 5:
        print("  => Jitter cao: CPU throttle/undervoltage hoac serial bi qua tai.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baud", type=int, default=0,
                    help="0 = tu dong theo board (ESP32 921600, STM32 115200); hoac nhap cu the")
    ap.add_argument("--esp-baud", type=int, default=921600)
    ap.add_argument("--stm-baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--roundtrip", action="store_true",
                    help="do latency lenh GETCFG -> telemetry (chi STM32)")
    args = ap.parse_args()
    esp_baud = args.baud if args.baud > 0 else args.esp_baud
    stm_baud = args.baud if args.baud > 0 else args.stm_baud

    rclpy.init()
    probe = SerialLatencyProbe(esp_baud)

    print(f"Thu {args.seconds:.0f} giay telemetry (passive)...")
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)

    stats("STM32 /robot/bridge/stm32/rx", probe.stm_arrivals, probe.stm_sizes,
          stm_baud, 10.0)
    stats("ESP32 /robot/bridge/esp32/rx", probe.esp_arrivals, probe.esp_sizes,
          esp_baud, 20.0)

    if args.roundtrip:
        print("\n=== ACTIVE: latency lenh GETCFG (STM32) ===")
        lat = []
        for _ in range(10):
            before = len(probe.stm_arrivals)
            t0 = time.monotonic()
            probe.stm_pub.publish(String(data="GETCFG"))
            while len(probe.stm_arrivals) == before and time.monotonic() - t0 < 0.5:
                rclpy.spin_once(probe, timeout_sec=0.01)
            if len(probe.stm_arrivals) > before:
                lat.append((time.monotonic() - t0) * 1000.0)
            time.sleep(0.15)
        if lat:
            print(f"  latency: avg={statistics.mean(lat):.1f}ms "
                  f"min={min(lat):.1f}ms max={max(lat):.1f}ms (n={len(lat)})")
            print("  (gồm: DDS xuoi + UART TX cmd + firmware xu ly + UART TX telemetry + DDS nguoc)")
        else:
            print("  khong nhan duoc echo - kiem tra STM32 co online khong")

    probe.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
