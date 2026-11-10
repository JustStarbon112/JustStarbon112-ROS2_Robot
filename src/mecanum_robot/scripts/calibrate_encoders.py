#!/usr/bin/env python3
"""Encoder/odometry calibration run for the mecanum chassis.

Designed for a robot whose wheels are lifted off the ground: the wheels
spin freely, so the encoder counts are not contaminated by tyre slip and
the chassis cannot drive into anything.  Two phases are run.

Phase 1 -- per-wheel saturation (``PWM4``)
    Each wheel is driven alone at full open-loop PWM.  The count rate of
    that wheel gives its maximum speed, and comparing the count-derived
    speed with the ``rpm`` the ESP32 reports in the same frame shows
    whether the ``RPM4`` feedback the STM32 closes its loop on is scaled
    correctly.  A mismatch there directly scales every odometry number.

Phase 2 -- the eight mecanum directions
    Use ``--pwm-mode`` to exercise the STM32 directly through the laptop
    controller. PWM4 is refreshed at 10 Hz (the STM32 watchdog is 300 ms),
    and the script aborts unless live telemetry confirms the link and output.

Every sample is stored, so the analysis can be repeated offline without
driving the robot again.

Typical use (workspace root, ROS 2 sourced)::

    python3 src/mecanum_robot/scripts/calibrate_encoders.py \
        --phase both --direction-duration 10 --out /tmp/calib.json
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
    from sensor_msgs.msg import Imu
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

# Per-wheel CPR (counts per output-wheel revolution), FL/FR/RL/RR.
CPR = (1048.4, 1076.1, 1096.0, 1048.0)
WHEEL_RADIUS_M = 0.040
WHEELBASE_M = 0.237958
TRACK_WIDTH_M = 0.209557
WHEEL_NAMES = ("FL", "FR", "RL", "RR")


@dataclass
class Sample:
    t: float
    counts: List[int]
    esp_rpm: List[float]
    esp_wheel_m: List[float]
    esp_glitch: List[int]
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


@dataclass
class Phase1Result:
    wheel: str = ""
    pwm: float = 0.0
    duration_s: float = 0.0
    count_rate_cps: List[float] = field(default_factory=list)
    count_rad_s: List[float] = field(default_factory=list)
    count_rpm: List[float] = field(default_factory=list)
    esp_rpm: List[float] = field(default_factory=list)
    esp_wheel_mps: List[float] = field(default_factory=list)
    glitch_rejected: List[int] = field(default_factory=list)
    note: str = ""


@dataclass
class DirectionResult:
    name: str = ""
    commanded_vx: float = 0.0
    commanded_vy: float = 0.0
    duration_s: float = 0.0
    wheel_rad_s: List[float] = field(default_factory=list)
    wheel_mps: List[float] = field(default_factory=list)
    count_rpm: List[float] = field(default_factory=list)
    esp_rpm: List[float] = field(default_factory=list)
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
    note: str = ""
    samples: List[Dict] = field(default_factory=list)


def wheel_mps_to_body(wheel_mps: List[float]) -> Tuple[float, float, float]:
    """Forward kinematics, identical to mecanum_robot.kinematics."""
    fl, fr, rl, rr = wheel_mps
    k = (WHEELBASE_M + TRACK_WIDTH_M) / 2.0
    vx = (fl + fr + rl + rr) / 4.0
    vy = (-fl + fr + rl - rr) / 4.0
    wz = (-fl + fr - rl + rr) / (4.0 * k)
    return vx, vy, wz


class Calibration(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("encoder_calibration")
        self.args = args
        self.latest_esp: Optional[Dict] = None
        self.latest_stm: Optional[Dict] = None
        self.latest_hardware: Optional[Dict] = None
        self.last_esp_time = 0.0
        self.last_stm_time = 0.0
        self.last_hardware_time = 0.0
        self.latest_odom_raw: Optional[Odometry] = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_imu: Optional[Imu] = None
        self.create_subscription(String, "/robot/bridge/esp32/rx", self.on_esp, qos_profile_sensor_data)
        self.create_subscription(String, "/robot/bridge/stm32/rx", self.on_stm, qos_profile_sensor_data)
        self.create_subscription(String, "/robot/hardware/status", self.on_hardware, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom_raw", self.on_odom_raw, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.command_pub = self.create_publisher(String, "/robot/command", 10)

    # ------------------------------------------------------------------
    def on_esp(self, msg: String) -> None:
        try:
            self.latest_esp = json.loads(msg.data)
            self.last_esp_time = time.monotonic()
        except json.JSONDecodeError:
            return

    def on_stm(self, msg: String) -> None:
        try:
            self.latest_stm = json.loads(msg.data)
            self.last_stm_time = time.monotonic()
        except json.JSONDecodeError:
            return

    def on_hardware(self, msg: String) -> None:
        try:
            self.latest_hardware = json.loads(msg.data)
            self.last_hardware_time = time.monotonic()
        except json.JSONDecodeError:
            return

    def on_odom_raw(self, msg: Odometry) -> None:
        self.latest_odom_raw = msg

    def on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def on_imu(self, msg: Imu) -> None:
        self.latest_imu = msg

    # ------------------------------------------------------------------
    @staticmethod
    def yaw_of(pose) -> float:
        return math.atan2(
            2.0 * (pose.orientation.w * pose.orientation.z),
            1.0 - 2.0 * (pose.orientation.z ** 2),
        )

    def esp_field(self, key: str, length: int) -> List:
        data = self.latest_esp or {}
        value = data.get(key)
        if not isinstance(value, list) or len(value) != length:
            return []
        return list(value)

    def snapshot(self, t: float) -> Optional[Sample]:
        counts = self.esp_field("encoder_count", 4)
        if len(counts) != 4:
            return None
        try:
            counts = [int(value) for value in counts]
        except (TypeError, ValueError):
            return None
        esp_rpm = [float(v) for v in self.esp_field("rpm", 4)]
        esp_wheel_m = [float(v) for v in self.esp_field("wheel_m", 4)]
        glitch = [int(v) for v in self.esp_field("encoder_glitch_rejected", 4)]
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
            t=t, counts=counts, esp_rpm=esp_rpm, esp_wheel_m=esp_wheel_m, esp_glitch=glitch,
            odom_x=odom_x, odom_y=odom_y, odom_yaw=odom_yaw,
            odom_vx=odom_vx, odom_vy=odom_vy, odom_wz=odom_wz,
            ekf_x=ekf_x, ekf_y=ekf_y, ekf_yaw=ekf_yaw, imu_yaw=imu_yaw,
        )

    # ------------------------------------------------------------------
    def send_command(self, target: str, command: str) -> None:
        """Send a command through the controller.

        ``robot_controller`` is the only publisher of ``/robot/bridge/stm32/tx``
        and ``/robot/bridge/esp32/tx``; publishing to those topics directly
        does nothing, because the controller's own command is the one the
        bridge forwards.  The controller re-publishes whatever arrives on
        ``/robot/command``, so every command has to go through it.
        """
        self.command_pub.publish(
            String(data=json.dumps({"target": target, "command": command}, separators=(",", ":")))
        )

    def publish_twist(self, vx: float, vy: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def stop_wheels(self) -> None:
        """Stop the wheels through the same path the dashboard uses."""
        self.send_command("esp32", "MOTION_HINT,0,0,0")
        for _ in range(10):
            self.send_command("stm32", "PWM4,0,0,0,0")
            rclpy.spin_once(self, timeout_sec=0.05)
        self.send_command("both", "STOP")
        self.spin(0.3)

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------
    # Phase 1: one wheel alone at full PWM
    # ------------------------------------------------------------------
    def phase1(self) -> List[Phase1Result]:
        results: List[Phase1Result] = []
        pwm = self.args.pwm
        for index, name in enumerate(WHEEL_NAMES):
            self.get_logger().info(f"=== phase 1: banh {name} PWM={pwm:g} ===")
            self.stop_wheels()
            rclpy.spin_once(self, timeout_sec=0.2)
            values = [0.0, 0.0, 0.0, 0.0]
            values[index] = pwm
            # Open loop: the STM32 drives the raw PWM, no speed loop, so the
            # count rate shows the motor's real capability.
            self.send_command("stm32", "PIDEN,0")
            self.spin(0.3)
            self.send_command("stm32", "PWM4," + ",".join(f"{v:g}" for v in values))
            samples: List[Sample] = []
            start = time.monotonic()
            deadline = start + self.args.wheel_duration
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
                snap = self.snapshot(time.monotonic())
                if snap is not None:
                    samples.append(snap)
            self.stop_wheels()

            result = Phase1Result(wheel=name, pwm=pwm, duration_s=time.monotonic() - start)
            if len(samples) >= 3:
                window = samples[len(samples) // 4: 3 * len(samples) // 4]
                first, last = window[0], window[-1]
                dt = last.t - first.t
                if dt > 0.0:
                    result.count_rate_cps = [
                        (last.counts[i] - first.counts[i]) / dt for i in range(4)
                    ]
                    result.count_rad_s = [
                        value / CPR[i] * 2.0 * math.pi for i, value in enumerate(result.count_rate_cps)
                    ]
                    result.count_rpm = [value * 60.0 / (2.0 * math.pi) for value in result.count_rad_s]
                    result.esp_rpm = last.esp_rpm
                    result.esp_wheel_mps = last.esp_wheel_m
                    result.glitch_rejected = last.esp_glitch
            else:
                result.note = "khong du mau"
            results.append(result)
            self.get_logger().info(
                f"    {name}: count rpm={result.count_rpm[index] if result.count_rpm else 0:.1f} "
                f"esp rpm={result.esp_rpm[index] if result.esp_rpm else 0:.1f} "
                f"glitch={result.glitch_rejected[index] if result.glitch_rejected else 0}"
            )
            time.sleep(self.args.rest_s)
        return results

    def pattern_pwm(self, vx_factor: float, vy_factor: float) -> List[float]:
        """Open-loop PWM for the four wheels of one mecanum direction.

        The wheel pattern is the one the inverse kinematics produces:
        FL = vx - vy, FR = vx + vy, RL = vx + vy, RR = vx - vy, normalised
        so the fastest wheel uses the full PWM.  A wheel that would need to
        run backwards gets the opposite sign, exactly like the controller.
        """
        pwm = self.args.pwm
        pattern = [
            vx_factor - vy_factor,
            vx_factor + vy_factor,
            vx_factor + vy_factor,
            vx_factor - vy_factor,
        ]
        peak = max(abs(value) for value in pattern) or 1.0
        return [pwm * value / peak for value in pattern]

    # ------------------------------------------------------------------
    # Phase 2: the eight mecanum directions
    # ------------------------------------------------------------------
    def phase2(self) -> List[DirectionResult]:
        results: List[DirectionResult] = []
        speed = self.args.speed_mps
        for direction_index, (name, vx_factor, vy_factor) in enumerate(DIRECTIONS, start=1):
            self.get_logger().info(f"=== phase 2: huong {name} ===")
            self.stop_wheels()
            rclpy.spin_once(self, timeout_sec=0.2)
            norm = math.hypot(vx_factor, vy_factor) or 1.0
            vx = speed * vx_factor / norm
            vy = speed * vy_factor / norm
            samples: List[Sample] = []
            start = time.monotonic()
            deadline = start + self.args.direction_duration
            if self.args.pwm_mode:
                # Open-loop PWM4 with the mecanum wheel pattern of this
                # direction.  FL/FR/RL/RR signs follow body_to_wheel_mps:
                # FL = vx - vy, FR = vx + vy, RL = vx + vy, RR = vx - vy.
                pwm_values = self.pattern_pwm(vx_factor, vy_factor)
                motion_angle = math.degrees(math.atan2(vy_factor, vx_factor)) % 360.0
                self.send_command("stm32", "PIDEN,0")
                self.spin(0.3)
                command = "PWM4," + ",".join(f"{v:g}" for v in pwm_values)
            while time.monotonic() < deadline:
                if self.args.pwm_mode:
                    self.send_command("esp32", f"MOTION_HINT,{motion_angle:g},{self.args.pwm:g},0")
                    self.send_command("stm32", command)
                else:
                    self.publish_twist(vx, vy)
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.args.pwm_mode:
                    self.assert_motion_interlocks()
                    pwm = self.latest_stm.get("pwm", []) if self.latest_stm else []
                    if time.monotonic() - start > 1.5 and not any(abs(float(v)) > 0 for v in pwm):
                        raise RuntimeError(f"STM32 không xác nhận PWM đầu ra ở hướng {name}; dừng bài test")
                snap = self.snapshot(time.monotonic())
                if snap is not None:
                    samples.append(snap)
            self.stop_wheels()

            result = DirectionResult(
                name=name, commanded_vx=vx, commanded_vy=vy,
                duration_s=time.monotonic() - start, sample_count=len(samples),
            )
            if len(samples) >= 3:
                window = samples[len(samples) // 4: 3 * len(samples) // 4]
                first, last = window[0], window[-1]
                dt = last.t - first.t
                if dt > 0.0:
                    result.wheel_rad_s = [
                        (last.counts[i] - first.counts[i]) / CPR[i] * 2.0 * math.pi / dt
                        for i in range(4)
                    ]
                    result.wheel_mps = [v * WHEEL_RADIUS_M for v in result.wheel_rad_s]
                    result.count_rpm = [v * 60.0 / (2.0 * math.pi) for v in result.wheel_rad_s]
                    result.esp_rpm = last.esp_rpm
                    result.body_vx, result.body_vy, result.body_wz = wheel_mps_to_body(result.wheel_mps)
                    result.odom_x, result.odom_y, result.odom_yaw = last.odom_x, last.odom_y, last.odom_yaw
                    result.ekf_x, result.ekf_y, result.ekf_yaw = last.ekf_x, last.ekf_y, last.ekf_yaw
                    result.imu_yaw = last.imu_yaw
            result.samples = [s.__dict__ for s in samples]
            results.append(result)
            self.get_logger().info(
                f"    count wheel rpm={[round(v, 1) for v in result.count_rpm]} "
                f"body vx={result.body_vx:+.3f} vy={result.body_vy:+.3f} wz={result.body_wz:+.3f} "
                f"(cmd {vx:+.3f},{vy:+.3f})"
            )
            time.sleep(self.args.rest_s)
            if direction_index in (4, 8):
                self.get_logger().info("Tạm nghỉ an toàn 10 giây trước khi tiếp tục/hoàn tất")
                self.spin(10.0)
        return results

    def assert_motion_interlocks(self) -> None:
        """Abort immediately if telemetry/link goes stale or a safety stop is active."""
        now = time.monotonic()
        if now - self.last_stm_time > 0.75 or self.latest_stm is None:
            raise RuntimeError("Mất telemetry STM32 trong khi thử; dừng bài test")
        if now - self.last_esp_time > 0.75 or self.latest_esp is None:
            raise RuntimeError("Mất telemetry ESP32 trong khi thử; dừng bài test")
        if now - self.last_hardware_time > 2.0 or self.latest_hardware is None:
            raise RuntimeError("Mất trạng thái gateway phần cứng trong khi thử; dừng bài test")
        if not self.latest_hardware.get("stm32_connected"):
            raise RuntimeError("Gateway báo STM32 mất kết nối; dừng bài test")
        stm, esp = self.latest_stm, self.latest_esp
        if not bool(int(stm.get("link_ok", 0))) or bool(int(stm.get("safety_stop", 1))):
            raise RuntimeError(f"STM32 đang interlock: link_ok={stm.get('link_ok')} safety_stop={stm.get('safety_stop')}")
        if bool(int(esp.get("safety_stop", 1))):
            raise RuntimeError(f"ESP32 đang safety_stop={esp.get('safety_stop')}")


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("1", "2", "both"), default="both")
    parser.add_argument("--pwm", type=float, default=255.0, help="open-loop PWM for phase 1")
    parser.add_argument("--wheel-duration", type=float, default=6.0)
    parser.add_argument("--direction-duration", type=float, default=10.0)
    parser.add_argument("--speed-mps", type=float, default=0.25, help="body speed for phase 2")
    parser.add_argument("--rest-s", type=float, default=1.5)
    parser.add_argument("--pwm-mode", action="store_true",
                        help="phase 2 uses open-loop PWM4 with the mecanum wheel pattern "
                             "instead of /cmd_vel (max PWM per direction)")
    parser.add_argument("--lidar-yaw-offset-deg", type=float, default=180.0)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--out", default="/tmp/encoder_calibration.json")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.dry_run:
        print(f"phase={args.phase} pwm={args.pwm:g} speed={args.speed_mps} m/s")
        for name, vx, vy in DIRECTIONS:
            norm = math.hypot(vx, vy) or 1.0
            print(f"  {name:9s} vx={args.speed_mps * vx / norm:+.3f} vy={args.speed_mps * vy / norm:+.3f}")
        return 0

    rclpy.init()
    node = Calibration(args)
    payload: Dict[str, List] = {"phase1": [], "phase2": []}
    try:
        node.get_logger().info("Cho 2s de moi trang thai va kiem tra telemetry")
        node.spin(2.0)
        if not node.esp_field("encoder_count", 4):
            raise RuntimeError("Không nhận encoder ESP32; chưa chạy bài test")
        if args.phase in ("2", "both") and args.pwm_mode:
            if node.command_pub.get_subscription_count() == 0:
                raise RuntimeError("Không có robot_controller nhận /robot/command; hãy khởi chạy controller trước")
            if node.latest_stm is None or node.latest_hardware is None:
                raise RuntimeError("Thiếu telemetry STM32/gateway; chưa chạy bài test")
            if not node.latest_hardware.get("stm32_connected"):
                raise RuntimeError("Gateway báo STM32 chưa kết nối; chưa chạy bài test")
        node.send_command("both", "MODE,MANUAL")
        node.send_command("stm32", "PIDEN,0")
        if args.phase in ("2", "both") and args.pwm_mode:
            # ESP32 only clears its manual-mode stop while a fresh motion hint
            # is arriving; keep the hint alive during the gateway relay settle.
            hint_deadline = time.monotonic() + 1.2
            while time.monotonic() < hint_deadline:
                node.send_command("esp32", "MOTION_HINT,0,255,0")
                rclpy.spin_once(node, timeout_sec=0.05)
        else:
            node.spin(1.0)
        if args.phase in ("2", "both") and args.pwm_mode:
            node.assert_motion_interlocks()
            if int(node.latest_stm.get("mode", 0)) != 1:
                raise RuntimeError(f"STM32 chưa vào MANUAL (mode={node.latest_stm.get('mode')}); chưa chạy bài test")
        if args.phase in ("1", "both"):
            payload["phase1"] = [r.__dict__ for r in node.phase1()]
        if args.phase in ("2", "both"):
            payload["phase2"] = [r.__dict__ for r in node.phase2()]
    finally:
        try:
            node.stop_wheels()
        finally:
            with open(args.out, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2)
            node.get_logger().info(f"Ket qua da luu: {args.out}")
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
