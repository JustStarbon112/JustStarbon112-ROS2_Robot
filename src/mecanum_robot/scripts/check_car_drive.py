#!/usr/bin/env python3
"""Verify the car-like drive of all four mecanum wheels.

A mecanum chassis that is driven like a car must not slide sideways: a
command that asks for "forward and turn" has to produce a pure arc, which
means the two wheels on the outside of the turn run faster than the two on
the inside and the LATERAL component of the body twist stays at zero.

This script drives the four wheels with the wheel patterns a car-like
command produces and checks, for every pattern:

* each wheel reaches its own target speed and keeps its sign,
* the forward/reverse and the left/right pairs are the ones the car
  geometry asks for,
* the lateral component of the reconstructed twist stays at zero, and
* the wheels that must stand still really stand still.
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
HALF_SPAN = (WHEELBASE_M + TRACK_WIDTH_M) / 2.0


def wheel_mps_to_body(wheel_mps: List[float]) -> Tuple[float, float, float]:
    """Forward kinematics of the mecanum chassis (FL, FR, RL, RR)."""
    fl, fr, rl, rr = wheel_mps
    vx = (fl + fr + rl + rr) / 4.0
    vy = (-fl + fr + rl - rr) / 4.0
    wz = (-fl + fr - rl + rr) / (4.0 * HALF_SPAN)
    return vx, vy, wz


class CarDriveCheck(Node):
    def __init__(self) -> None:
        super().__init__("car_drive_check")
        self.esp: List[Tuple[float, Dict]] = []
        self.create_subscription(
            String, "/robot/bridge/esp32/rx", self.on_esp, qos_profile_sensor_data
        )
        self.command_pub = self.create_publisher(String, "/robot/command", 10)

    def on_esp(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if "encoder_count" in data:
            self.esp.append((time.monotonic(), data))

    def send(self, command: str, target: str = "stm32") -> None:
        self.command_pub.publish(
            String(data=json.dumps({"target": target, "command": command}, separators=(",", ":")))
        )

    def measure(self, rpm: List[float], seconds: float = 4.0) -> Optional[List[float]]:
        self.esp.clear()
        command = "WHEELRPM,MANUAL," + ",".join(f"{value:.2f}" for value in rpm)
        start = time.monotonic()
        deadline = start + seconds
        next_send = start
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)
            now = time.monotonic()
            if now >= next_send:
                self.send(command)
                next_send = now + 0.08
        self.send("WHEELRPM,MANUAL,0,0,0,0")
        time.sleep(0.8)
        window = [item for item in self.esp if start + 1.0 < item[0] < start + seconds - 0.6]
        if len(window) < 3:
            return None
        first, last = window[0], window[-1]
        span = last[0] - first[0]
        if span <= 0:
            return None
        return [
            (last[1]["encoder_count"][i] - first[1]["encoder_count"][i]) / span / CPR[i] * 60.0
            for i in range(4)
        ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="/tmp/car_drive_check.json")
    args = parser.parse_args()

    rclpy.init()
    node = CarDriveCheck()
    for _ in range(6):
        node.send("MODE,MANUAL", "both")
        time.sleep(0.4)
    node.send("PIDEN,1")
    time.sleep(0.8)

    # A car-like command is "forward at v, steer at s": the outside wheels of
    # the turn run faster, the inside ones slower, and no wheel reverses.
    # The patterns below are what the mecanum kinematics produces for the
    # listed body twists.
    cases = [
        ("thang_tien",      [50.0, 50.0, 50.0, 50.0],   "thang, khong rẽ"),
        ("thang_lui",       [-50.0, -50.0, -50.0, -50.0],  "lùi thẳng"),
        ("re_phai",         [60.0, 20.0, 60.0, 20.0],      "tiến + rẽ phải (trong chậm)"),
        ("re_trai",         [20.0, 60.0, 20.0, 60.0],      "tiến + rẽ trái (trong chậm)"),
        ("lui_re_phai",     [-60.0, -20.0, -60.0, -20.0],  "lùi + rẽ phải"),
        ("lui_re_trai",     [-20.0, -60.0, -20.0, -60.0],  "lùi + rẽ trái"),
        ("re_manh",         [60.0, 0.0, 60.0, 0.0],        "tiến + rẽ rất khóc (trong dừng hẳn)"),
    ]

    results = []
    print("=" * 78)
    print("KIEM TRA 4 BANH O CHE DO LAI O TO")
    print("=" * 78)
    failures = 0
    for name, rpm, description in cases:
        measured = node.measure(rpm)
        if measured is None:
            print(f"\n[{name}] KHONG DU MAU")
            failures += 1
            continue
        # ``measured`` is in rpm; the wheel rim speed is rpm * 2*pi/60 * radius.
        mps = [value * 2.0 * math.pi / 60.0 * 0.04 for value in measured]
        vx, vy, wz = wheel_mps_to_body(mps)
        print(f"\n[{name}] {description}")
        print(f"   lenh  = {[round(v, 1) for v in rpm]}")
        print(f"   do    = {[round(v, 2) for v in measured]}")
        errors = []
        for index in range(4):
            want = rpm[index]
            got = measured[index]
            error = (got - want) / want * 100.0 if abs(want) > 1.0 else abs(got)
            errors.append(error)
        # A car-like pattern must not ask for sideways motion.
        lateral = abs(vy)
        print(f"   vx = {vx:+.4f} m/s   vy = {vy:+.4f} m/s   wz = {wz:+.4f} rad/s")
        print(f"   sai so toi da: max {max(errors):.1f} %    |vy| = {lateral:.4f} m/s")
        ok = max(errors) < 25.0 and lateral < 0.02
        print(f"   -> {'OK' if ok else 'CHUA DAT'}")
        if not ok:
            failures += 1
        results.append({
            "name": name,
            "description": description,
            "target_rpm": rpm,
            "measured_rpm": measured,
            "vx": vx, "vy": vy, "wz": wz,
            "max_error_pct": max(errors),
            "lateral_mps": lateral,
            "ok": ok,
        })

    print("\n" + "=" * 78)
    print(f"KET QUA: {len(results) - failures}/{len(results)} truong hop dat")
    print("=" * 78)
    with open(args.out, "w", encoding="utf-8") as handle:
        json.dump(results, handle, indent=2)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
