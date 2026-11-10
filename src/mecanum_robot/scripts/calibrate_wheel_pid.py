#!/usr/bin/env python3
"""Calibrate the STM32 wheel-speed PID so a mecanum arc keeps its shape.

Turning a mecanum chassis needs the inner wheels to run slower than the
outer ones.  The roller coupling of the outer wheels drags the inner ones
along, so without a real speed loop the inner wheels overspeed by roughly
2x and the robot drives a much wider arc than commanded.

The firmware already supports a per-wheel PID (``PIDW``), but the project
ships with the gains at zero, which leaves only the cross-coupling
correction - that one equalises the wheels relative to each other and
cannot pull a single wheel back to its target.

This script measures the response of every wheel for a set of candidate
gains and reports the one that tracks the commanded speed best, both for a
straight run and for the inner/outer pair of a hard turn.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from typing import Dict, List, Optional, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
except ImportError:
    print("ROS 2 chưa được source.", file=sys.stderr)
    raise SystemExit(2)

CPR = (1048.4, 1076.1, 1096.0, 1048.0)
WHEEL_NAMES = ("FL", "FR", "RL", "RR")
WHEELBASE_M = 0.237958
TRACK_WIDTH_M = 0.209557


class PidCalibration(Node):
    def __init__(self) -> None:
        super().__init__("pid_calibration")
        self.esp: List[Tuple[float, Dict]] = []
        self.stm: List[Tuple[float, Dict]] = []
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, qos_profile_sensor_data)
        self.create_subscription(String, "/robot/bridge/stm32/rx", self.on_stm, qos_profile_sensor_data)
        self.command_pub = self.create_publisher(String, "/robot/command", 10)

    def on_esp(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if "encoder_count" in data:
            self.esp.append((time.monotonic(), data))

    def on_stm(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.stm.append((time.monotonic(), data))

    def send(self, target: str, command: str) -> None:
        self.command_pub.publish(
            String(data=json.dumps({"target": target, "command": command}, separators=(",", ":")))
        )

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive(self, rpm: List[float], seconds: float) -> Tuple[List[float], List[float]]:
        """Hold the given wheel targets and return (measured rpm, target rpm)."""
        self.esp.clear()
        self.stm.clear()
        command = "WHEELRPM,MANUAL," + ",".join(f"{value:.2f}" for value in rpm)
        start = time.monotonic()
        deadline = start + seconds
        next_send = start
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)
            now = time.monotonic()
            if now >= next_send:
                self.send("stm32", command)
                next_send = now + 0.08
        self.send("stm32", "WHEELRPM,MANUAL,0,0,0,0")
        self.spin(1.0)
        window = [item for item in self.esp if start + seconds * 0.4 < item[0] < start + seconds * 0.85]
        if len(window) < 3:
            return [], []
        first, last = window[0], window[-1]
        span = last[0] - first[0]
        if span <= 0:
            return [], []
        measured = [
            (last[1]["encoder_count"][i] - first[1]["encoder_count"][i]) / span / CPR[i] * 60.0
            for i in range(4)
        ]
        return measured, list(rpm)


def report(title: str, measured: List[float], target: List[float]) -> Dict[str, float]:
    print(f"\n  {title}")
    errors = []
    for index, name in enumerate(WHEEL_NAMES):
        want = target[index]
        got = measured[index]
        error = (got - want) / want * 100.0 if abs(want) > 1.0 else 0.0
        errors.append(abs(error))
        print(f"    {name}: lenh {want:7.1f} -> do {got:7.2f} rpm   ({error:+6.1f} %)")
    worst = max(errors) if errors else 0.0
    print(f"    sai so lon nhat: {worst:.1f} %")
    return {"worst_error_pct": worst}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kps", default="0,1.5,3,5")
    parser.add_argument("--ki", default="0.0")
    parser.add_argument("--kd", default="0.0")
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--out", default="/tmp/pid_calibration.json")
    args = parser.parse_args()

    rclpy.init()
    node = PidCalibration()
    for _ in range(6):
        node.send("both", "MODE,MANUAL")
        node.spin(0.4)
    node.send("stm32", "PIDEN,1")
    node.spin(0.8)

    kp_values = [float(value) for value in args.kps.split(",")]
    ki = float(args.ki)
    kd = float(args.kd)

    # A hard right turn: the inner (right) wheels must run at half the speed
    # of the outer (left) ones.
    turn_rpm = [60.0, 20.0, 60.0, 20.0]
    straight_rpm = [50.0, 50.0, 50.0, 50.0]

    results = []
    for kp in kp_values:
        for index, name in enumerate(WHEEL_NAMES):
            node.send("stm32", f"PIDW,{name},{kp:.4f},{ki:.4f},{kd:.4f}")
            node.spin(0.2)
        print(f"\n{'=' * 70}\nKP = {kp}  (ki={ki}, kd={kd})")
        measured, _ = node.drive(straight_rpm, args.duration)
        straight = report("CHAY THANG (50 rpm ca 4 banh)", measured, straight_rpm) if measured else {}
        measured, _ = node.drive(turn_rpm, args.duration)
        turn = report("CHAY LAI O TO (ngoai 60 / trong 20 rpm)", measured, turn_rpm) if measured else {}
        results.append({
            "kp": kp, "ki": ki, "kd": kd,
            "straight": straight, "turn": turn,
        })

    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(results, handle, indent=2)
    print(f"\nKet qua luu: {args.out}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
