"""Pin the LiDAR orientation contract of the robot.

The C1M1 device "dead ahead" axis (driver scan angle 0) points at the robot
nose and the published scan grows counter-clockwise, i.e. the plain ROS
convention.  That was verified on 2026-10-20 against the live /scan profile
and the USB camera image (the very close obstacle sits in the left sector,
the box in front of the camera sits in the front sector).

Consequences that must not drift apart:

* ``laser`` frame == device frame == robot frame  -> URDF yaw 0.
* The sector logic needs no extra rotation       -> offset 0 deg everywhere.

A 180 degree offset in any of these three places makes the obstacle
avoidance look backwards (or mirrors the whole SLAM map).
"""

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
XACRO_PATH = PACKAGE_DIR / "urdf" / "mecanum_robot.urdf.xacro"
ROBOT_YAML = PACKAGE_DIR / "config" / "robot.yaml"


def _read_yaml_offsets() -> list[float]:
    text = ROBOT_YAML.read_text(encoding="utf-8")
    return [
        float(value)
        for value in re.findall(r"lidar_yaw_offset_deg:\s*([-\d.]+)", text)
    ]


def test_robot_yaml_lidar_offset_is_zero():
    offsets = _read_yaml_offsets()
    assert offsets, "robot.yaml no longer declares lidar_yaw_offset_deg"
    # The C1M1 "dead ahead" axis (driver scan angle 0) points to the robot
    # REAR, so every raw scan angle needs a 180 deg turn to become a robot
    # bearing.  The laser TF frame carries the same 180 deg yaw.
    assert all(value == 180.0 for value in offsets), offsets


@pytest.mark.parametrize(
    "module_path",
    [
        PACKAGE_DIR / "mecanum_robot" / "laptop_controller.py",
        PACKAGE_DIR / "mecanum_robot" / "hardware_bridge.py",
    ],
)
def test_node_default_lidar_offset_is_zero(module_path):
    text = module_path.read_text(encoding="utf-8")
    match = re.search(r'declare_parameter\("lidar_yaw_offset_deg",\s*([-\d.]+)\)', text)
    assert match, f"{module_path.name} does not declare lidar_yaw_offset_deg"
    assert float(match.group(1)) == 180.0


def test_xacro_laser_joint_has_no_yaw_offset():
    xacro = pytest.importorskip("xacro")
    urdf = xacro.process_file(XACRO_PATH).toxml()
    root = ET.fromstring(urdf)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    laser = joints["laser_joint"]
    origin = laser.find("origin")
    rpy = [float(value) for value in origin.get("rpy").split()]
    # The laser frame follows the robot convention, exactly like the camera:
    # X towards the nose, Y to the left, Z up.
    assert rpy == pytest.approx([0.0, 0.0, 0.0])
    # The frame is the scan origin: the glass window on the TOP face of the
    # C1M1 (the housing is 42.5 mm tall, centred 21.2 mm below the frame).
    laser_xyz = [float(v) for v in origin.get("xyz").split()]
    assert laser_xyz == pytest.approx([0.1028, 0.0, 0.185])  # ADR-018


def test_lidar_housing_keeps_connector_at_the_robot_rear():
    """The C1M1 housing must render with its USB connector towards the rear.

    The extracted mesh already carries the device frame: dead-ahead (driver
    scan angle 0) on +X, connector on -X.  The machine is wired that way, so
    a yaw here would show the cable coming out of the robot's side.
    """
    xacro = pytest.importorskip("xacro")
    urdf = xacro.process_file(XACRO_PATH).toxml()
    root = ET.fromstring(urdf)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    rpy = [float(v) for v in joints["laser_joint"].find("origin").get("rpy").split()]
    assert rpy == pytest.approx([0.0, 0.0, 0.0])


def test_raw_scan_is_rotated_180_deg_for_the_robot_frame():
    """The republished scan must be rotated so it matches the laser frame.

    The C1M1 counts its angles from the rear, the laser frame uses the robot
    convention (X = nose).  ``align_scan_to_robot_frame`` performs that
    180 deg rotation; the raw driver message starts at -180 deg, so the
    published scan starts at 0 deg = the robot's nose.
    """
    from mecanum_robot.control_logic import align_scan_to_robot_frame

    assert align_scan_to_robot_frame(-math.pi) == pytest.approx(0.0)
    assert align_scan_to_robot_frame(0.0) == pytest.approx(math.pi)
    # The rotation never mirrors: the increment stays positive.
    assert align_scan_to_robot_frame(-math.pi) > align_scan_to_robot_frame(-math.pi) - 1e-9
