#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

from .control_logic import filter_laser_scan


def prepare_scan_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                        *, filter_enabled=True, speckle_distance_m=0.30,
                        speckle_window=2):
    """Return the range list published to the laptop.

    This is pure so the Pi-side filter can be tested without ROS.  When the
    filter is disabled the input is copied untouched; the safety interlock in
    ``hardware_bridge`` reads the raw ``/scan_full`` topic instead of this one.
    """
    if not filter_enabled:
        return list(ranges)
    return filter_laser_scan(
        ranges,
        angle_min,
        angle_increment,
        range_min,
        range_max,
        speckle_distance_m=float(speckle_distance_m),
        speckle_window=max(1, int(speckle_window)),
    )


class ScanThrottle(Node):
    def __init__(self):
        super().__init__('scan_throttle')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('decimate', 2)
        # ADR-118: raw LiDAR cleaning runs on the Pi before the tunnel.  Keep
        # this opt-in until the safety checks against /scan_full pass.
        self.declare_parameter('filter_enabled', False)
        self.declare_parameter('filter_speckle_distance_m', 0.30)
        self.declare_parameter('filter_speckle_window', 2)
        self.rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.dec = max(1, int(self.get_parameter('decimate').value))
        self.filter_enabled = bool(self.get_parameter('filter_enabled').value)
        self.filter_speckle_distance_m = max(
            0.0, float(self.get_parameter('filter_speckle_distance_m').value)
        )
        self.filter_speckle_window = max(
            1, int(self.get_parameter('filter_speckle_window').value)
        )
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_full', self.cb, qos_profile_sensor_data)
        self.published = 0
        self.published_at_report = 0
        self.last_report = time.monotonic()
        # A minimum-period gate aliases a 10 Hz source to 5 Hz whenever the
        # requested cap is between 5 and 10 Hz. A small token bucket meets the
        # 7 Hz target on average while publishing only scans that arrived.
        self.tokens = 1.0
        self.last_input_time = 0.0
        self.last_publish_time = 0.0
        self.last_input = 0.0
        self.last_warning = 0.0
        self.received = 0
        self.create_timer(2.0, self.check_input)
        self.create_timer(5.0, self.report_filter)
        self.get_logger().info(
            f'scan_throttle: /scan_full -> /scan rate={self.rate}Hz '
            f'decimate={self.dec} filter={"on" if self.filter_enabled else "off"}'
        )

    def cb(self, msg):
        now = time.monotonic()
        if self.last_input_time > 0.0:
            elapsed = max(0.0, now - self.last_input_time)
            self.tokens = min(2.0, self.tokens + elapsed * self.rate)
        self.last_input_time = now
        self.last_input = now
        self.received += 1
        if self.received == 1:
            self.get_logger().info(
                f'First LiDAR scan received: frame={msg.header.frame_id}, '
                f'samples={len(msg.ranges)}, angle_increment={msg.angle_increment:.6f}'
            )
        if self.tokens < 1.0:
            return
        self.tokens -= 1.0
        # ADR-118: clean range/speckle on the Pi before decimation.  The
        # safety interlock keeps using the untouched /scan_full stream.
        msg.ranges = prepare_scan_ranges(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            filter_enabled=self.filter_enabled,
            speckle_distance_m=self.filter_speckle_distance_m,
            speckle_window=self.filter_speckle_window,
        )
        output_scan_period = (
            now - self.last_publish_time
            if self.last_publish_time > 0.0
            else float(msg.scan_time)
        )
        self.last_publish_time = now
        if self.dec > 1:
            msg.ranges = msg.ranges[::self.dec]
            if msg.intensities:
                msg.intensities = msg.intensities[::self.dec]
            msg.angle_increment *= self.dec
            msg.time_increment *= self.dec
            if msg.ranges:
                msg.angle_max = msg.angle_min + (len(msg.ranges) - 1) * msg.angle_increment
        # LaserScan.scan_time is the interval between scans. Dropping scans
        # changes that interval, so report the measured output period; per-ray
        # acquisition timing remains in time_increment.
        if math.isfinite(output_scan_period) and output_scan_period > 0.0:
            msg.scan_time = output_scan_period
        self.pub.publish(msg)
        self.published += 1

    def report_filter(self):
        """Log a low-rate filter counter; no extra DDS topic is created."""
        if not self.filter_enabled:
            return
        now = time.monotonic()
        elapsed = max(1e-6, now - self.last_report)
        delta = self.published - self.published_at_report
        self.last_report = now
        self.published_at_report = self.published
        self.get_logger().info(
            f'scan_filter: in={self.received} out={self.published} '
            f'out_hz={delta / elapsed:.2f}'
        )

    def check_input(self):
        now = time.monotonic()
        if self.last_input and now - self.last_input <= 2.0:
            return
        if now - self.last_warning >= 5.0:
            self.get_logger().warning(
                'No input on /scan_full; SLAM cannot build an occupancy map until LiDAR scans arrive.'
            )
            self.last_warning = now

def main():
    rclpy.init()
    n = ScanThrottle()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
