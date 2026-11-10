#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

class ScanThrottle(Node):
    def __init__(self):
        super().__init__('scan_throttle')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('decimate', 2)
        self.rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.dec = max(1, int(self.get_parameter('decimate').value))
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_full', self.cb, qos_profile_sensor_data)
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
        self.get_logger().info(f'scan_throttle: /scan_full -> /scan rate={self.rate}Hz decimate={self.dec}')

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
