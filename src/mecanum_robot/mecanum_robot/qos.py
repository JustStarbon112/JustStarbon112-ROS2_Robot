"""Small ROS QoS profiles tuned to avoid stale command/video queues over Wi-Fi."""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

# Navigation scans must not build a backlog if a consumer falls behind. Keep
# reliable delivery for compatibility with AMCL/SLAM subscribers, but retain
# only the newest queued scan.
LATEST_SCAN_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# ESP32 encoder frames feed wheel odometry and the EKF. Unlike display-only
# sensor streams, losing a burst of these frames makes the controller declare
# encoder odometry stale. Keep only the newest pending frame while asking DDS
# to retransmit packets lost on the laptop <-> Pi tunnel.
ENCODER_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# Low-rate hardware telemetry and link status cross the Pi/laptop tunnel. Use
# reliable delivery so a short UDP loss does not leave the UI/controller with
# a stale board state. Keep depth one: only the newest diagnostic frame matters.
HARDWARE_LINK_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# Compressed images are complete JPEG packets, so dropping a DDS packet can
# make the decoder reject the whole frame.  Keep the queue at one frame (no
# latency buildup), but use RELIABLE delivery for this stream.
CAMERA_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

COMMAND_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# Robot state must be RELIABLE because RViz and SLAM Toolbox request reliable
# odometry/range streams. A small queue still prevents stale data buildup.
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# /map is published by map_server as a latched snapshot in AMCL mode. The
# controller also turns that grid into the MarkerArray used by the project's
# RViz configuration. Subscribe transient-local so the saved map is delivered
# even when the controller starts or reconnects after map_server's first send.
MAP_SNAPSHOT_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# The converted occupancy cloud is a snapshot in localization mode: map_server
# publishes /map once, and the RViz window may be restarted after that when the
# dashboard switches its fixed frame from odom to map. Retain the latest cloud
# so the newly started RViz subscriber receives the saved map immediately.
MAP_VISUAL_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
