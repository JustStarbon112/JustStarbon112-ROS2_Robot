#!/usr/bin/env python3
"""Measure effective ESP32 counts per *output-wheel* revolution, wheel by wheel.

Robot must be securely lifted, motors STOP, and each tire marked with a line.
The operator turns one wheel by a known number of complete output revolutions;
no PPR/gear-ratio assumption is used. Other encoder channels are logged to
detect electrical/mechanical cross-coupling.
"""

from __future__ import annotations

import json
import statistics
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


WHEELS = ("FL", "FR", "RL", "RR")
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class EncoderCPRCalibration(Node):
    def __init__(self):
        super().__init__("encoder_cpr_calibration")
        self.command_pub = self.create_publisher(String, "/robot/command", 10)
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, QOS)
        self.esp = None
        self.esp_time = 0.0

    def on_esp(self, message):
        try:
            frame = json.loads(message.data)
        except (json.JSONDecodeError, TypeError):
            return
        if frame.get("src") == "esp32" and len(frame.get("encoder_count", [])) == 4:
            self.esp = frame
            self.esp_time = time.monotonic()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(0.05, deadline - time.monotonic()))

    def wait_esp(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.esp is not None and time.monotonic() - self.esp_time < 0.3:
                return
        raise RuntimeError("Không nhận được encoder ESP32 mới; dừng hiệu chuẩn")

    def command(self, target, value):
        self.command_pub.publish(String(data=json.dumps({"target": target, "command": value})))

    def reset(self):
        self.command("both", "STOP")
        self.spin_for(0.15)
        self.command("esp32", "RESETENC")
        self.spin_for(0.25)
        self.wait_esp()
        return [int(value) for value in self.esp["encoder_count"]]

    def wait_for_enter_and_capture(self, prompt):
        input(prompt)
        self.spin_for(0.25)
        self.wait_esp()
        return [int(value) for value in self.esp["encoder_count"]]


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm-wheels-lifted", action="store_true", required=True)
    parser.add_argument("--turns", type=int, default=10,
                        help="số vòng quay trọn vẹn cho mỗi lần đo (khuyến nghị >=10)")
    parser.add_argument("--repeats", type=int, default=3,
                        help="số lần đo độc lập cho mỗi bánh")
    parser.add_argument("--output", default="encoder_cpr_calibration.json")
    args = parser.parse_args()
    if args.turns < 5 or not 1 <= args.repeats <= 10:
        parser.error("Dùng --turns >= 5 và --repeats trong khoảng 1..10")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = EncoderCPRCalibration()
    rows = {wheel: [] for wheel in WHEELS}
    idle_delta = [0, 0, 0, 0]
    try:
        node.wait_esp()
        print("Đang gửi STOP tới ESP32 và STM32; xác nhận robot được kê chắc.", flush=True)
        if node.command_pub.get_subscription_count() < 1:
            raise RuntimeError("Không thấy laptop_controller; không thể truyền STOP/CPR4 an toàn")
        node.command("both", "STOP")
        node.spin_for(0.4)
        if int(node.esp.get("mode", -1)) != 0:
            raise RuntimeError("ESP32 chưa ở STOP")

        print("Đo nhiễu nền: không chạm robot trong 5 giây.", flush=True)
        before = node.reset()
        node.spin_for(5.0)
        node.wait_esp()
        idle_delta = [int(a) - b for a, b in zip(node.esp["encoder_count"], before)]
        print(f"Encoder count lúc đứng yên (5 s), FL/FR/RL/RR: {idle_delta}", flush=True)

        for wheel_index, wheel in enumerate(WHEELS):
            for trial in range(1, args.repeats + 1):
                baseline = node.reset()
                print(
                    f"\n{wheel} — lần {trial}/{args.repeats}: đánh dấu lốp,"
                    f" xoay đúng {args.turns} vòng trọn theo chiều lăn tiến.\n"
                    "Giữ 3 bánh còn lại đứng yên; nhấn Enter sau khi kết thúc.",
                    flush=True,
                )
                final = node.wait_for_enter_and_capture("Sẵn sàng thì xoay bánh, xong nhấn Enter: ")
                delta = [int(a) - b for a, b in zip(final, baseline)]
                rows[wheel].append({
                    "trial": trial,
                    "count_delta_FL_FR_RL_RR": delta,
                    "counts_per_wheel_revolution": abs(delta[wheel_index]) / args.turns,
                    "cross_wheel_counts": [abs(value) for i, value in enumerate(delta) if i != wheel_index],
                })
                print(json.dumps(rows[wheel][-1], separators=(",", ":")), flush=True)

        summary = {}
        for index, wheel in enumerate(WHEELS):
            estimates = [row["counts_per_wheel_revolution"] for row in rows[wheel]]
            med = statistics.median(estimates)
            mad = statistics.median(abs(value - med) for value in estimates)
            signs = [1 if row["count_delta_FL_FR_RL_RR"][index] > 0 else -1
                     for row in rows[wheel]]
            summary[wheel] = {
                "effective_counts_per_output_wheel_rev_median": med,
                "repeatability_mad_percent": (100.0 * mad / med) if med else None,
                "forward_rotation_sign_each_trial": signs,
                "trial_values": estimates,
            }

        result = {
            "method": "manual marked output-wheel rotations; ESP32 rising-A count; no assumed PPR or gear ratio",
            "turns_per_trial": args.turns,
            "repeats": args.repeats,
            "idle_count_delta_5s_FL_FR_RL_RR": idle_delta,
            "wheel_order": list(WHEELS),
            "trials": rows,
            "summary": summary,
            "warning": "Do not enable STM32 PID or replace odometry constants until repeatability and forward signs pass review.",
        }
        output = Path(args.output)
        output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"\nKết quả CPR theo từng bánh đã lưu: {output.resolve()}", flush=True)
        print(json.dumps(summary, indent=2), flush=True)

        quality_ok = (
            max(abs(value) for value in idle_delta) <= 2
            and all(max(signs) == min(signs) == 1 for signs in
                    (summary[wheel]["forward_rotation_sign_each_trial"] for wheel in WHEELS))
            and all(summary[wheel]["repeatability_mad_percent"] is not None
                    and summary[wheel]["repeatability_mad_percent"] <= 1.5 for wheel in WHEELS)
            and all(sum(row["cross_wheel_counts"]) <= 0.01 * args.turns
                    * summary[wheel]["effective_counts_per_output_wheel_rev_median"]
                    for wheel in WHEELS for row in rows[wheel])
        )
        if not quality_ok:
            print("CHƯA ÁP DỤNG CPR: phép đo chưa đạt ngưỡng nhiễu/chiều/độ lặp. Kiểm tra dấu bánh và chạy lại.", flush=True)
            return

        cpr = [summary[wheel]["effective_counts_per_output_wheel_rev_median"] for wheel in WHEELS]
        node.command("esp32", "CPR4," + ",".join(f"{value:.4f}" for value in cpr))
        deadline = time.monotonic() + 2.0
        observed = None
        while rclpy.ok() and time.monotonic() < deadline:
            node.spin_for(0.1)
            observed = node.esp.get("encoder_cpr") if node.esp else None
            if isinstance(observed, list) and len(observed) == 4 and all(
                abs(float(a) - b) <= max(1.0, 0.005 * b) for a, b in zip(observed, cpr)
            ):
                break
        if not (isinstance(observed, list) and len(observed) == 4 and all(
            abs(float(a) - b) <= max(1.0, 0.005 * b) for a, b in zip(observed, cpr)
        )):
            print("ESP32 chưa xác nhận CPR4; không thay đổi cấu hình chạy hiện tại. Nạp firmware hỗ trợ CPR4 rồi chạy lại.", flush=True)
            return
        print(f"CPR4 đã áp dụng runtime; ESP32 báo: {observed}", flush=True)
        config_path = Path(__file__).resolve().parents[1] / "src/mecanum_robot/config/encoder_calibration.yaml"
        yaml_text = (
            "# Generated from marked output-wheel turns by calibrate_encoder_cpr.py.\n"
            "robot_controller:\n  ros__parameters:\n"
            + "".join(f"    encoder_cpr_{wheel.lower()}: {value:.4f}\n"
                      for wheel, value in zip(WHEELS, cpr))
        )
        config_path.write_text(yaml_text, encoding="utf-8")
        print(f"Đã lưu cấu hình nguồn: {config_path}; build lại để tồn tại sau reboot.", flush=True)
    except KeyboardInterrupt:
        print("Đã hủy hiệu chuẩn.", flush=True)
    finally:
        if rclpy.ok():
            node.command("both", "STOP")
            node.spin_for(0.4)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
