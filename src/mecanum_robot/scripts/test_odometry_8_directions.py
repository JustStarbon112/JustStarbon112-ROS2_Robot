#!/usr/bin/env python3
"""8-direction encoder/odometry calibration run for the mecanum chassis.

The robot drives the eight mecanum directions one after another while this
script records, for every direction:

* the raw encoder counts reported by the ESP32 (``encoder_count``) as a
  time series, so the steady-state wheel speed of each wheel can be
  derived exactly (counts / CPR / dt -> rad/s),
* the wheel-only odometry the controller integrates (``/odom_raw``),
* the EKF pose (``/odom``) and the Madgwick yaw (``/imu/data``) for
  cross-checking, and
* the LiDAR clearance in the direction of travel, in the robot frame.

The last point matters for safety: the room is cramped (a chair sits about
26 cm to the robot's right), so the script refuses to start a direction it
cannot complete safely and shortens the run to the distance the LiDAR
actually allows.  ``--dry-run`` prints the plan and exits.

Typical use (workspace root, ROS 2 sourced)::

    python3 src/mecanum_robot/scripts/test_odometry_8_directions.py \
        --duration 10 --speed-mps 0.10 --out /tmp/odom8.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
except ImportError:  # pragma: no cover - ROS 2 not sourced
    print("ROS 2 chưa được source. Hãy chạy:\n"
          "  source /opt/ros/humble/setup.bash\n"
          "  source install/setup.bash", file=sys.stderr)
    raise SystemExit(2)

from mecanum_robot.control_logic import laser_sector_clearances_cm

# The eight mecanum directions as (name, vx_factor, vy_factor) in the ROS
# body frame (+x forward, +y left).
DIRECTIONS: Tuple[Tuple[str, float, float], ...] = (
    ("tien", 1.0, 0.0),
    ("lui", -1.0, 0.0),
    ("trai", 0.0, 1.0),
    ("phai", 0.0, -1.0),
    ("cheo_tl", 1.0, 1.0),
    ("cheo_tr", 1.0, -1.0),
    ("cheo_bl", -1.0, 1.0),
    ("cheo_br", -1.0, -1.0),
)

# Which LiDAR sector protects which direction.  ``laser_sector_clearances_cm``
# returns (front, left, right, rear) in the robot frame.
SECTOR_BY_DIRECTION = {
    "tien": 0, "lui": 3, "trai": 1, "phai": 2,
    "cheo_tl": 0, "cheo_tr": 2, "cheo_bl": 1, "cheo_br": 2,
}

# Per-wheel CPR (counts per output-wheel revolution), FL/FR/RL/RR.
CPR = (1048.4, 1076.1, 1096.0, 1048.0)
WHEEL_RADIUS_M = 0.040


@dataclass
class Sample:
    t: float
    counts: List[int]
    esp_rpm: List[float]
    odom_x: float
    odom_y: float
    odom_yaw: float
    odom_vx: float
    odom_vy: float
    odom_wz: float
    ekf_x: float
    ekf_y: float
    ekf_yaw: float
    imu_yaw: float
    clear_front: Optional[float]
    clear_left: Optional[float]
    clear_right: Optional[float]
    clear_rear: Optional[float]


@dataclass
class DirectionResult:
    name: str
    commanded_vx: float = 0.0
    commanded_vy: float = 0.0
    planned_duration_s: float = 0.0
    actual_duration_s: float = 0.0
    min_clearance_cm: Optional[float] = None
    aborted: bool = False
    note: str = ""
    # Clearance at the start and end of the run, per sector.  The sector
    # that shrinks is the direction the chassis really travelled, which
    # checks the kinematics against the physical world without any human
    # measurement.
    clearance_start: List[Optional[float]] = field(default_factory=list)
    clearance_end: List[Optional[float]] = field(default_factory=list)
    clearance_delta_cm: List[Optional[float]] = field(default_factory=list)
    inferred_direction: str = ""
    # ESP32's own filtered rpm for cross-checking the raw counts.
    esp_rpm: List[float] = field(default_factory=list)
    # The full sample series, kept so the analysis can be repeated offline.
    samples: List[Dict] = field(default_factory=list)
    # Derived from the steady-state window of the samples.
    wheel_rad_s: List[float] = field(default_factory=list)
    wheel_mps: List[float] = field(default_factory=list)
    body_vx: float = 0.0
    body_vy: float = 0.0
    body_wz: float = 0.0
    odom_x: float = 0.0
    odom_y: float = 0.0
    odom_yaw: float = 0.0
    ekf_x: float = 0.0
    ekf_y: float = 0.0
    ekf_yaw: float = 0.0
    imu_yaw: float = 0.0
    sample_count: int = 0


class OdometryCalibration(Node):
    """Drive the eight directions and collect the encoder evidence."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("odometry_8dir_test")
        self.args = args
        self.latest_esp: Optional[Dict] = None
        self.latest_scan: Optional[LaserScan] = None
        self.latest_odom_raw: Optional[Odometry] = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_imu: Optional[Imu] = None

        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom_raw", self.on_odom_raw, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.command_pub = self.create_publisher(String, "/robot/command", 10)

    # ------------------------------------------------------------------
    # subscriptions
    # ------------------------------------------------------------------
    def on_esp(self, msg: String) -> None:
        try:
            self.latest_esp = json.loads(msg.data)
        except json.JSONDecodeError:
            return

    def on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def on_odom_raw(self, msg: Odometry) -> None:
        self.latest_odom_raw = msg

    def on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def on_imu(self, msg: Imu) -> None:
        self.latest_imu = msg

    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------
    def clearances_cm(self) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
        """(front, left, right, rear) clearance in cm, in the robot frame.

        Uses the production helper so the safety envelope is identical to
        the obstacle-avoidance logic the robot itself uses.
        """
        scan = self.latest_scan
        if scan is None:
            return (None, None, None, None)
        return laser_sector_clearances_cm(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max,
            angle_offset_rad=math.radians(self.args.lidar_yaw_offset_deg),
        )

    def counts(self) -> Optional[List[int]]:
        data = self.latest_esp
        if not data:
            return None
        raw = data.get("encoder_count")
        if not isinstance(raw, list) or len(raw) != 4:
            return None
        try:
            return [int(value) for value in raw]
        except (TypeError, ValueError):
            return None

    def send_command(self, target: str, command: str) -> None:
        self.command_pub.publish(
            String(data=json.dumps({"target": target, "command": command}, separators=(",", ":")))
        )

    def publish_twist(self, vx: float, vy: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def stop(self) -> None:
        for _ in range(6):
            self.publish_twist(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)
        time.sleep(0.5)
        for _ in range(3):
            self.publish_twist(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    @staticmethod
    def yaw_of(pose) -> float:
        return math.atan2(
            2.0 * (pose.orientation.w * pose.orientation.z),
            1.0 - 2.0 * (pose.orientation.z ** 2),
        )

    def snapshot(self, t: float) -> Optional[Sample]:
        counts = self.counts()
        if counts is None:
            return None
        clear = self.clearances_cm()
        esp_rpm: List[float] = []
        data = self.latest_esp or {}
        raw_rpm = data.get("rpm")
        if isinstance(raw_rpm, list) and len(raw_rpm) == 4:
            try:
                esp_rpm = [float(value) for value in raw_rpm]
            except (TypeError, ValueError):
                esp_rpm = []
        odom_x = odom_y = odom_yaw = 0.0
        odom_vx = odom_vy = odom_wz = 0.0
        if self.latest_odom_raw is not None:
            pose = self.latest_odom_raw.pose.pose
            odom_x, odom_y, odom_yaw = pose.position.x, pose.position.y, self.yaw_of(pose)
            twist = self.latest_odom_raw.twist.twist
            odom_vx, odom_vy, odom_wz = twist.linear.x, twist.linear.y, twist.angular.z
        ekf_x = ekf_y = ekf_yaw = 0.0
        if self.latest_odom is not None:
            pose = self.latest_odom.pose.pose
            ekf_x, ekf_y, ekf_yaw = pose.position.x, pose.position.y, self.yaw_of(pose)
        imu_yaw = 0.0
        if self.latest_imu is not None:
            q = self.latest_imu.orientation
            imu_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
        return Sample(
            t=t, counts=list(counts), esp_rpm=esp_rpm,
            odom_x=odom_x, odom_y=odom_y, odom_yaw=odom_yaw,
            odom_vx=odom_vx, odom_vy=odom_vy, odom_wz=odom_wz,
            ekf_x=ekf_x, ekf_y=ekf_y, ekf_yaw=ekf_yaw, imu_yaw=imu_yaw,
            clear_front=clear[0], clear_left=clear[1], clear_right=clear[2], clear_rear=clear[3],
        )

    # ------------------------------------------------------------------
    # the actual measurement
    # ------------------------------------------------------------------
    def run_direction(self, name: str, vx_factor: float, vy_factor: float) -> DirectionResult:
        result = DirectionResult(name=name)
        norm = math.hypot(vx_factor, vy_factor) or 1.0
        vx = self.args.speed_mps * vx_factor / norm
        vy = self.args.speed_mps * vy_factor / norm
        result.commanded_vx = vx
        result.commanded_vy = vy
        result.planned_duration_s = self.args.duration

        clearances = self.clearances_cm()
        sector = SECTOR_BY_DIRECTION[name]
        protective = clearances[sector]
        result.min_clearance_cm = protective

        # Distance budget: how far the robot may travel before the
        # protective sector gets too close.
        if protective is None:
            budget = self.args.max_distance_m
        else:
            budget = max(0.0, (protective - self.args.margin_cm) / 100.0)
        budget = min(budget, self.args.max_distance_m)

        if budget < self.args.min_distance_m:
            result.aborted = True
            result.note = (
                f"bo qua: clearance {protective if protective is None else round(protective)}cm "
                f"khong du cho quang duong an toan"
            )
            self.get_logger().warning(f"[{name}] {result.note}")
            return result

        # Duration is capped by the distance the LiDAR allows.
        duration = min(self.args.duration, budget / max(self.args.speed_mps, 1e-6))
        result.planned_duration_s = duration

        # Settle so the wheels are stopped and the counts are stable.
        self.stop()
        rclpy.spin_once(self, timeout_sec=0.2)
        if self.counts() is None:
            result.aborted = True
            result.note = "khong nhan duoc encoder_count tu ESP32"
            return result
        result.clearance_start = list(self.clearances_cm())

        samples: List[Sample] = []
        start = time.monotonic()
        deadline = start + duration
        while time.monotonic() < deadline:
            self.publish_twist(vx, vy)
            rclpy.spin_once(self, timeout_sec=0.02)
            snap = self.snapshot(time.monotonic())
            if snap is not None:
                samples.append(snap)
            # Abort when the protective sector gets dangerous.
            value = self.clearances_cm()[sector]
            if value is not None and value < self.args.abort_clearance_cm:
                result.aborted = True
                result.note = f"dung: clearance {value:.0f}cm < {self.args.abort_clearance_cm}cm"
                break
        result.actual_duration_s = time.monotonic() - start
        self.stop()
        result.clearance_end = list(self.clearances_cm())

        self.analyse(result, samples)
        return result

    @staticmethod
    def infer_direction(result: DirectionResult) -> str:
        """Name the direction the chassis really travelled.

        The LiDAR sector whose clearance shrinks is the side the robot
        moved towards.  This is an independent physical check of the
        kinematics: it does not use the encoders at all.
        """
        start, end = result.clearance_start, result.clearance_end
        if len(start) < 4 or len(end) < 4:
            return ""
        names = ("truoc", "trai", "phai", "sau")
        deltas: List[Tuple[float, str]] = []
        for index in range(4):
            if start[index] is None or end[index] is None:
                continue
            deltas.append((end[index] - start[index], names[index]))
        if not deltas:
            return ""
        deltas.sort(key=lambda item: item[0])
        closest, name = deltas[0]
        if closest > -3.0:
            return f"khong ro (nhat bien {closest:+.0f}cm)"
        return f"{name} ({closest:+.0f}cm)"

    def analyse(self, result: DirectionResult, samples: List[Sample]) -> None:
        """Derive the steady-state wheel speeds and the body twist."""
        result.samples = [sample.__dict__ for sample in samples]
        if len(samples) < 3:
            result.note = (result.note + "; it du lieu de phan tich").strip("; ")
            return
        result.sample_count = len(samples)

        # Use the middle of the run: the first samples still contain the
        # start-up transient of the wheel-speed loop and the last ones the
        # braking ramp.
        window = samples[len(samples) // 4: 3 * len(samples) // 4]
        if len(window) < 2:
            window = samples
        first, last = window[0], window[-1]
        dt = last.t - first.t
        if dt <= 0.0:
            return

        # Raw encoder counts -> per-wheel angular rate.  The ESP32 already
        # applies the ENCDIR sign convention, so the counts are already in
        # a "forward = positive" frame.
        result.wheel_rad_s = [
            (last.counts[i] - first.counts[i]) / CPR[i] * 2.0 * math.pi / dt
            for i in range(4)
        ]
        result.wheel_mps = [value * WHEEL_RADIUS_M for value in result.wheel_rad_s]

        # Mecanum forward kinematics (the exact inverse of the controller's
        # body_to_wheel_mps) so the result can be compared with the command.
        fl, fr, rl, rr = result.wheel_mps
        wheelbase, track = 0.237958, 0.209557
        k = (wheelbase + track) / 2.0
        result.body_vx = (fl + fr + rl + rr) / 4.0
        result.body_vy = (-fl + fr + rl - rr) / 4.0
        result.body_wz = (-fl + fr - rl + rr) / (4.0 * k)

        result.odom_x, result.odom_y, result.odom_yaw = last.odom_x, last.odom_y, last.odom_yaw
        result.ekf_x, result.ekf_y, result.ekf_yaw = last.ekf_x, last.ekf_y, last.ekf_yaw
        result.imu_yaw = last.imu_yaw

        # Clearance change per sector -> the direction the chassis really
        # travelled, measured by the LiDAR instead of the encoders.
        if result.clearance_start and result.clearance_end:
            result.clearance_delta_cm = [
                (end - start) if (start is not None and end is not None) else None
                for start, end in zip(result.clearance_start, result.clearance_end)
            ]
        result.inferred_direction = self.infer_direction(result)

        # ESP32's own filtered rpm, for cross-checking the raw counts.
        data = self.latest_esp or {}
        rpm = data.get("rpm")
        if isinstance(rpm, list) and len(rpm) == 4:
            try:
                result.esp_rpm = [float(value) for value in rpm]
            except (TypeError, ValueError):
                result.esp_rpm = []

    def run(self) -> List[DirectionResult]:
        results: List[DirectionResult] = []
        for name, vx, vy in DIRECTIONS:
            self.get_logger().info(f"=== huong: {name} ===")
            result = self.run_direction(name, vx, vy)
            results.append(result)
            self.get_logger().info(
                f"    measured body vx={result.body_vx:+.3f} vy={result.body_vy:+.3f} "
                f"wz={result.body_wz:+.3f} (commanded {result.commanded_vx:+.3f}, "
                f"{result.commanded_vy:+.3f}) | huong thuc te: {result.inferred_direction}"
            )
            if result.aborted and result.note.startswith("dung"):
                self.get_logger().warning("gap clearance, dung toan bo phiep do")
                break
            time.sleep(self.args.rest_s)
        self.stop()
        return results


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=10.0, help="seconds per direction")
    parser.add_argument("--speed-mps", type=float, default=0.10, help="body speed for the test")
    parser.add_argument("--rest-s", type=float, default=1.5, help="pause between directions")
    parser.add_argument("--lidar-yaw-offset-deg", type=float, default=180.0)
    parser.add_argument("--margin-cm", type=float, default=20.0,
                        help="clearance kept in reserve while driving")
    parser.add_argument("--min-distance-m", type=float, default=0.25,
                        help="a direction is skipped when less than this is drivable")
    parser.add_argument("--max-distance-m", type=float, default=3.0)
    parser.add_argument("--abort-clearance-cm", type=float, default=20.0,
                        help="stop the run when the protective sector drops below this")
    parser.add_argument("--dry-run", action="store_true", help="print the plan and exit")
    parser.add_argument("--out", default="/tmp/odometry_8dir_results.json")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.dry_run:
        print(f"Ke hoach: {len(DIRECTIONS)} huong, toi da {args.duration:.0f}s, "
              f"toc do {args.speed_mps} m/s, margin {args.margin_cm:.0f}cm")
        for name, vx, vy in DIRECTIONS:
            norm = math.hypot(vx, vy) or 1.0
            print(f"  {name:9s} vx={args.speed_mps * vx / norm:+.3f} "
                  f"vy={args.speed_mps * vy / norm:+.3f} sector={SECTOR_BY_DIRECTION[name]}")
        return 0

    rclpy.init()
    node = OdometryCalibration(args)
    try:
        node.get_logger().info("Cho 2s de moi trang thai va kiem tra telemetry")
        node.spin(2.0)
        if node.counts() is None:
            node.get_logger().error("Khong nhan duoc encoder_count - kiem tra /robot/bridge/esp32/rx")
            return 1
        node.send_command("both", "MODE,MANUAL")
        node.spin(1.0)
        results = node.run()
    finally:
        node.stop()
        node.send_command("both", "STOP")
        with open(args.out, "w", encoding="utf-8") as handle:
            json.dump([r.__dict__ for r in results], handle, indent=2)
        node.get_logger().info(f"Ket qua da luu: {args.out}")
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
