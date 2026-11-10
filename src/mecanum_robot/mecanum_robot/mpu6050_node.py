"""Publish calibrated MPU6050 vectors in the physical sensor frame.

Axis mounting is represented by the URDF TF from ``base_link`` to ``imu_link``;
this driver does not rotate measurements into the robot frame. A 6-DOF MPU6050
has no absolute heading reference, so its integrated yaw will drift.
"""

import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, Temperature

from .qos import SENSOR_QOS

try:
    import smbus
except ImportError:  # pragma: no cover - available in the Pi container
    smbus = None


MPU6050_WHO_AM_I = 0x75
MPU6050_PWR_MGMT_1 = 0x6B
MPU6050_SMPLRT_DIV = 0x19
MPU6050_CONFIG = 0x1A
MPU6050_GYRO_CONFIG = 0x1B
MPU6050_ACCEL_CONFIG = 0x1C
MPU6050_DATA = 0x3B
STANDARD_GRAVITY = 9.80665


def signed_word(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 65536 if value & 0x8000 else value


def low_pass_alpha(cutoff_hz: float, dt: float) -> float:
    """Return a sample-rate independent first-order low-pass coefficient."""
    if cutoff_hz <= 0.0:
        return 1.0
    return 1.0 - math.exp(-2.0 * math.pi * cutoff_hz * max(0.0, dt))


class Mpu6050Node(Node):
    def __init__(self):
        super().__init__("mpu6050")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("address", 0x68)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("calibration_samples", 300)
        self.declare_parameter("hardware_dlpf_cfg", 4)
        self.declare_parameter("accel_cutoff_hz", 3.0)
        self.declare_parameter("gyro_cutoff_hz", 8.0)
        self.declare_parameter("gyro_deadband_dps", 0.15)
        self.declare_parameter("stationary_gyro_dps", 0.35)
        self.declare_parameter("bias_adapt_rate", 0.002)

        self.bus_number = int(self.get_parameter("i2c_bus").value)
        self.address = int(self.get_parameter("address").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.rate_hz = max(10.0, min(200.0, float(self.get_parameter("publish_rate_hz").value)))
        self.required_calibration_samples = max(50, int(self.get_parameter("calibration_samples").value))
        self.hardware_dlpf_cfg = max(0, min(6, int(self.get_parameter("hardware_dlpf_cfg").value)))
        self.accel_cutoff_hz = max(0.1, float(self.get_parameter("accel_cutoff_hz").value))
        self.gyro_cutoff_hz = max(0.1, float(self.get_parameter("gyro_cutoff_hz").value))
        self.gyro_deadband = math.radians(max(0.0, float(self.get_parameter("gyro_deadband_dps").value)))
        self.stationary_gyro_dps = max(0.05, float(self.get_parameter("stationary_gyro_dps").value))
        self.bias_adapt_rate = max(0.0, min(0.02, float(self.get_parameter("bias_adapt_rate").value)))

        self.publisher = self.create_publisher(Imu, "/imu/data_raw", SENSOR_QOS)
        self.temperature_publisher = self.create_publisher(Temperature, "/imu/temperature", SENSOR_QOS)
        self.bus: Optional[object] = None
        self.last_connect_attempt = 0.0
        self.last_error_log = 0.0
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.calibration_sum = [0.0, 0.0, 0.0]
        self.calibration_square_sum = [0.0, 0.0, 0.0]
        self.calibration_accel_norm_sum = 0.0
        self.calibration_count = 0
        self.calibrated = False
        # Scale-only accelerometer calibration preserves the measured gravity
        # direction (needed by Madgwick) while correcting the MPU6050's gain
        # error so a stationary board measures exactly 1 g in magnitude.
        self.accel_scale = 1.0
        self.gyro_variance = [1.0e-6, 1.0e-6, 1.0e-6]
        self.filtered_accel = None
        self.filtered_gyro = None
        self.last_sample_time = None
        self.create_timer(1.0 / self.rate_hz, self.update)
        self.get_logger().info(
            f"MPU6050: I2C-{self.bus_number} address=0x{self.address:02x}; waiting for stationary calibration"
        )

    def connect_if_due(self) -> bool:
        if self.bus is not None:
            return True
        now = time.monotonic()
        if now - self.last_connect_attempt < 2.0:
            return False
        self.last_connect_attempt = now
        if smbus is None:
            self.log_error("Thiếu python3-smbus trong Raspberry Pi container")
            return False
        try:
            bus = smbus.SMBus(self.bus_number)
            identity = bus.read_byte_data(self.address, MPU6050_WHO_AM_I)
            if identity not in (0x68, 0x69):
                raise OSError(f"WHO_AM_I không hợp lệ: 0x{identity:02x}")
            # Wake up, select the X gyro clock, 200 Hz sampling and moderate
            # digital low-pass filtering. Ranges remain +/-2 g and +/-250 dps.
            bus.write_byte_data(self.address, MPU6050_PWR_MGMT_1, 0x01)
            time.sleep(0.05)
            bus.write_byte_data(self.address, MPU6050_SMPLRT_DIV, 0x04)
            bus.write_byte_data(self.address, MPU6050_CONFIG, self.hardware_dlpf_cfg)
            bus.write_byte_data(self.address, MPU6050_GYRO_CONFIG, 0x00)
            bus.write_byte_data(self.address, MPU6050_ACCEL_CONFIG, 0x00)
            self.bus = bus
            self.calibration_count = 0
            self.calibration_sum = [0.0, 0.0, 0.0]
            self.calibration_square_sum = [0.0, 0.0, 0.0]
            self.calibration_accel_norm_sum = 0.0
            self.calibrated = False
            self.filtered_accel = None
            self.filtered_gyro = None
            self.last_sample_time = None
            calibration_time_s = self.required_calibration_samples / self.rate_hz
            self.get_logger().info(
                "Đã kết nối MPU6050; giữ robot đứng yên khoảng "
                f"{calibration_time_s:.0f} giây để hiệu chuẩn gyro"
            )
            return True
        except (OSError, IOError) as exc:
            try:
                bus.close()
            except (UnboundLocalError, AttributeError):
                pass
            self.log_error(f"Không mở được MPU6050 trên /dev/i2c-{self.bus_number}: {exc}")
            return False

    def log_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self.last_error_log >= 5.0:
            self.get_logger().error(message)
            self.last_error_log = now

    def disconnect(self, exc: Exception) -> None:
        self.log_error(f"Mất kết nối MPU6050: {exc}")
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
        self.bus = None

    def read_sample(self):
        block = self.bus.read_i2c_block_data(self.address, MPU6050_DATA, 14)
        accel = [signed_word(block[i], block[i + 1]) / 16384.0 for i in (0, 2, 4)]
        temperature_c = signed_word(block[6], block[7]) / 340.0 + 36.53
        gyro = [signed_word(block[i], block[i + 1]) / 131.0 for i in (8, 10, 12)]
        return accel, gyro, temperature_c

    def update(self) -> None:
        if not self.connect_if_due():
            return
        try:
            accel_g, gyro_dps, temperature_c = self.read_sample()
        except (OSError, IOError) as exc:
            self.disconnect(exc)
            return

        if not self.calibrated:
            accel_norm = math.sqrt(sum(value * value for value in accel_g))
            gyro_norm = math.sqrt(sum(value * value for value in gyro_dps))
            # Do not learn motion as bias. Calibration resumes automatically
            # after the robot is placed still again.
            # Low-cost GY-521 modules can have several deg/s of constant
            # zero-rate offset (this unit is about 3.9 deg/s).  That offset is
            # exactly what this phase must measure, so only reject unmistakable
            # physical rotation rather than treating normal bias as motion.
            if abs(accel_norm - 1.0) > 0.12 or gyro_norm > 15.0:
                self.calibration_count = 0
                self.calibration_sum = [0.0, 0.0, 0.0]
                self.calibration_square_sum = [0.0, 0.0, 0.0]
                self.calibration_accel_norm_sum = 0.0
                return
            for index, value in enumerate(gyro_dps):
                self.calibration_sum[index] += value
                self.calibration_square_sum[index] += value * value
            self.calibration_accel_norm_sum += accel_norm
            self.calibration_count += 1
            if self.calibration_count < self.required_calibration_samples:
                return
            self.gyro_bias = [value / self.calibration_count for value in self.calibration_sum]
            self.gyro_variance = [
                max(
                    1.0e-7,
                    math.radians(
                        math.sqrt(max(0.0, square / self.calibration_count - bias * bias))
                    ) ** 2,
                )
                for square, bias in zip(self.calibration_square_sum, self.gyro_bias)
            ]
            mean_accel_norm = self.calibration_accel_norm_sum / self.calibration_count
            if math.isfinite(mean_accel_norm) and mean_accel_norm > 1.0e-6:
                self.accel_scale = 1.0 / mean_accel_norm
            self.calibrated = True
            self.get_logger().info(
                "Hiệu chuẩn MPU6050 xong; gyro bias [deg/s]="
                + ", ".join(f"{value:.3f}" for value in self.gyro_bias)
                + "; noise σ [deg/s]="
                + ", ".join(
                    f"{math.degrees(math.sqrt(value)):.3f}" for value in self.gyro_variance
                )
                + f"; accelerometer scale={self.accel_scale:.5f}"
            )

        residual_dps = [value - bias for value, bias in zip(gyro_dps, self.gyro_bias)]
        accel_norm = math.sqrt(sum(value * value for value in accel_g))
        residual_norm = math.sqrt(sum(value * value for value in residual_dps))
        # Slowly track temperature-dependent zero-rate drift, but only while
        # the board is unmistakably stationary.
        if abs(accel_norm - 1.0) < 0.060 and residual_norm < self.stationary_gyro_dps:
            for index, residual in enumerate(residual_dps):
                self.gyro_bias[index] += self.bias_adapt_rate * residual
            residual_dps = [value - bias for value, bias in zip(gyro_dps, self.gyro_bias)]
            # Compensate slow gain drift from temperature only while stationary.
            # Scaling (rather than subtracting a fixed gravity vector) keeps
            # the true gravity direction available to the attitude filter.
            target_scale = 1.0 / max(accel_norm, 1.0e-6)
            self.accel_scale += self.bias_adapt_rate * (target_scale - self.accel_scale)

        ax, ay, az = (value * self.accel_scale * STANDARD_GRAVITY for value in accel_g)
        gx, gy, gz = (math.radians(value) for value in residual_dps)
        now = time.monotonic()
        dt = 1.0 / self.rate_hz if self.last_sample_time is None else min(0.20, now - self.last_sample_time)
        self.last_sample_time = now
        accel_values = [ax, ay, az]
        gyro_values = [gx, gy, gz]
        if self.filtered_accel is None:
            self.filtered_accel = accel_values
            self.filtered_gyro = gyro_values
        else:
            accel_alpha = low_pass_alpha(self.accel_cutoff_hz, dt)
            gyro_alpha = low_pass_alpha(self.gyro_cutoff_hz, dt)
            self.filtered_accel = [
                previous + accel_alpha * (value - previous)
                for previous, value in zip(self.filtered_accel, accel_values)
            ]
            self.filtered_gyro = [
                previous + gyro_alpha * (value - previous)
                for previous, value in zip(self.filtered_gyro, gyro_values)
            ]
        ax, ay, az = self.filtered_accel
        gx, gy, gz = [0.0 if abs(value) < self.gyro_deadband else value for value in self.filtered_gyro]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx, gy, gz
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax, ay, az
        for axis, index in enumerate((0, 4, 8)):
            msg.angular_velocity_covariance[index] = self.gyro_variance[axis]
            msg.linear_acceleration_covariance[index] = 0.0025
        self.publisher.publish(msg)

        temperature = Temperature()
        temperature.header = msg.header
        temperature.temperature = temperature_c
        temperature.variance = 1.0
        self.temperature_publisher.publish(temperature)

    def destroy_node(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Mpu6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
