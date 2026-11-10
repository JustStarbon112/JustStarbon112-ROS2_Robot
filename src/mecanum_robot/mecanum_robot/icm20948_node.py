"""Publish calibrated ICM-20948 accelerometer and gyroscope data as ROS Imu."""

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


WHO_AM_I = 0x00
REG_BANK_SEL = 0x7F
PWR_MGMT_1 = 0x06
PWR_MGMT_2 = 0x07
ACCEL_XOUT_H = 0x2D
STANDARD_GRAVITY = 9.80665
ICM20948_ID = 0xEA


def signed_word(high: int, low: int) -> int:
    value = (high << 8) | low
    return value - 65536 if value & 0x8000 else value


def low_pass_alpha(cutoff_hz: float, dt: float) -> float:
    if cutoff_hz <= 0.0:
        return 1.0
    return 1.0 - math.exp(-2.0 * math.pi * cutoff_hz * max(0.0, dt))


class Icm20948Node(Node):
    """Read ICM-20948 over I2C and publish raw-frame calibrated vectors."""

    def __init__(self):
        super().__init__("icm20948")
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("address", 0x68)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("publish_rate_hz", 25.0)
        self.declare_parameter("calibration_samples", 300)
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
        self.accel_scale = 1.0
        self.gyro_variance = [1.0e-6, 1.0e-6, 1.0e-6]
        self.filtered_accel = None
        self.filtered_gyro = None
        self.last_sample_time = None
        self.create_timer(1.0 / self.rate_hz, self.update)
        self.get_logger().info(
            f"ICM-20948: I2C-{self.bus_number} address=0x{self.address:02x}; "
            "waiting for stationary calibration"
        )

    def select_bank(self, bank: int) -> None:
        self.bus.write_byte_data(self.address, REG_BANK_SEL, (bank & 0x03) << 4)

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
        bus = None
        try:
            bus = smbus.SMBus(self.bus_number)
            self.bus = bus
            self.select_bank(0)
            identity = bus.read_byte_data(self.address, WHO_AM_I)
            if identity != ICM20948_ID:
                raise OSError(f"WHO_AM_I không phải ICM-20948: 0x{identity:02x}")

            # Reset, select the auto clock, wake all six accel/gyro axes, and
            # configure ±2 g / ±250 deg/s with the device DLPFs enabled.
            bus.write_byte_data(self.address, PWR_MGMT_1, 0x80)
            time.sleep(0.10)
            self.select_bank(0)
            bus.write_byte_data(self.address, PWR_MGMT_1, 0x01)
            bus.write_byte_data(self.address, PWR_MGMT_2, 0x00)
            time.sleep(0.05)
            self.select_bank(2)
            bus.write_byte_data(self.address, 0x01, 0x19)  # GYRO_CONFIG_1
            bus.write_byte_data(self.address, 0x00, 0x00)  # GYRO_SMPLRT_DIV
            bus.write_byte_data(self.address, 0x14, 0x19)  # ACCEL_CONFIG
            bus.write_byte_data(self.address, 0x10, 0x00)  # ACCEL_SMPLRT_DIV_1
            bus.write_byte_data(self.address, 0x11, 0x00)  # ACCEL_SMPLRT_DIV_2
            self.select_bank(0)

            self.calibration_count = 0
            self.calibration_sum = [0.0, 0.0, 0.0]
            self.calibration_square_sum = [0.0, 0.0, 0.0]
            self.calibration_accel_norm_sum = 0.0
            self.calibrated = False
            self.filtered_accel = None
            self.filtered_gyro = None
            self.last_sample_time = None
            self.get_logger().info(
                "Đã kết nối ICM-20948 (WHO_AM_I=0xEA); giữ robot đứng yên "
                f"khoảng {self.required_calibration_samples / self.rate_hz:.0f} giây để hiệu chuẩn gyro"
            )
            return True
        except (OSError, IOError) as exc:
            self.bus = None
            if bus is not None:
                try:
                    bus.close()
                except Exception:
                    pass
            self.log_error(f"Không mở được ICM-20948 trên /dev/i2c-{self.bus_number}: {exc}")
            return False

    def log_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self.last_error_log >= 5.0:
            self.get_logger().error(message)
            self.last_error_log = now

    def disconnect(self, exc: Exception) -> None:
        self.log_error(f"Mất kết nối ICM-20948: {exc}")
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
        self.bus = None

    def read_sample(self):
        self.select_bank(0)
        data = self.bus.read_i2c_block_data(self.address, ACCEL_XOUT_H, 14)
        accel = [signed_word(data[i], data[i + 1]) / 16384.0 for i in (0, 2, 4)]
        gyro = [signed_word(data[i], data[i + 1]) / 131.0 for i in (6, 8, 10)]
        temperature_c = signed_word(data[12], data[13]) / 333.87 + 21.0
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
            if abs(accel_norm - 1.0) > 0.12 or gyro_norm > 15.0:
                self.calibration_count = 0
                self.calibration_sum = [0.0, 0.0, 0.0]
                self.calibration_square_sum = [0.0, 0.0, 0.0]
                self.calibration_accel_norm_sum = 0.0
                return
            for i, value in enumerate(gyro_dps):
                self.calibration_sum[i] += value
                self.calibration_square_sum[i] += value * value
            self.calibration_accel_norm_sum += accel_norm
            self.calibration_count += 1
            if self.calibration_count < self.required_calibration_samples:
                return
            self.gyro_bias = [v / self.calibration_count for v in self.calibration_sum]
            self.gyro_variance = [
                max(1.0e-7, math.radians(math.sqrt(max(0.0, sq / self.calibration_count - bias * bias))) ** 2)
                for sq, bias in zip(self.calibration_square_sum, self.gyro_bias)
            ]
            mean_norm = self.calibration_accel_norm_sum / self.calibration_count
            if math.isfinite(mean_norm) and mean_norm > 1.0e-6:
                self.accel_scale = 1.0 / mean_norm
            self.calibrated = True
            self.get_logger().info(
                "Hiệu chuẩn ICM-20948 xong; gyro bias [deg/s]="
                + ", ".join(f"{v:.3f}" for v in self.gyro_bias)
                + f"; accelerometer scale={self.accel_scale:.5f}"
            )

        residual = [v - b for v, b in zip(gyro_dps, self.gyro_bias)]
        accel_norm = math.sqrt(sum(v * v for v in accel_g))
        gyro_norm = math.sqrt(sum(v * v for v in residual))
        if abs(accel_norm - 1.0) < 0.060 and gyro_norm < self.stationary_gyro_dps:
            for i, value in enumerate(residual):
                self.gyro_bias[i] += self.bias_adapt_rate * value
            residual = [v - b for v, b in zip(gyro_dps, self.gyro_bias)]
            self.accel_scale += self.bias_adapt_rate * (1.0 / max(accel_norm, 1.0e-6) - self.accel_scale)

        accel_values = [v * self.accel_scale * STANDARD_GRAVITY for v in accel_g]
        gyro_values = [math.radians(v) for v in residual]
        now = time.monotonic()
        dt = 1.0 / self.rate_hz if self.last_sample_time is None else min(0.20, now - self.last_sample_time)
        self.last_sample_time = now
        if self.filtered_accel is None:
            self.filtered_accel, self.filtered_gyro = accel_values, gyro_values
        else:
            aa, ga = low_pass_alpha(self.accel_cutoff_hz, dt), low_pass_alpha(self.gyro_cutoff_hz, dt)
            self.filtered_accel = [p + aa * (v - p) for p, v in zip(self.filtered_accel, accel_values)]
            self.filtered_gyro = [p + ga * (v - p) for p, v in zip(self.filtered_gyro, gyro_values)]
        accel_values = self.filtered_accel
        gyro_values = [0.0 if abs(v) < self.gyro_deadband else v for v in self.filtered_gyro]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro_values
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel_values
        for axis, index in enumerate((0, 4, 8)):
            msg.angular_velocity_covariance[index] = self.gyro_variance[axis]
            msg.linear_acceleration_covariance[index] = 0.0025
        self.publisher.publish(msg)
        temp = Temperature()
        temp.header, temp.temperature, temp.variance = msg.header, temperature_c, 1.0
        self.temperature_publisher.publish(temp)

    def destroy_node(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Icm20948Node()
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
