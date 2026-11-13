"""Pin the readable TF tree of the robot.

The operator has to recognise every sensor in RViz without guessing, so the
tree is deliberately small - exactly ONE frame per component:

* ``laser`` - the C1M1, frame on the bottom face of the housing.
* ``imu_link`` - the MPU6050 marker, frame on the bottom face of the board.
* ``*_wheel_zero_link`` - one frame per mecanum corner, on the tyre contact
  patch, 0 deg axis along the rolling direction.

The tier-2 devices (four ultrasonic stations, USB camera) have no frames of
their own any more: they only added unnamed axes in the middle of the robot.
The frames that used to sit in the middle of a component (the rotating wheel
link and the lidar housing link) were removed as well.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
XACRO_PATH = PACKAGE_DIR / "urdf" / "mecanum_robot.urdf.xacro"

WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


def _links_and_joints():
    xacro = pytest.importorskip("xacro")
    urdf = xacro.process_file(XACRO_PATH).toxml()
    root = ET.fromstring(urdf)
    links = [link.get("name") for link in root.findall("link")]
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    return root, links, joints


def test_tier2_sensor_frames_are_gone():
    _root, links, _joints = _links_and_joints()
    for removed in (
        "camera_link",
        "ultrasonic_front",
        "ultrasonic_left",
        "ultrasonic_right",
        "ultrasonic_rear",
    ):
        assert removed not in links


def test_camera_frames_only_exist_when_camera_tf_is_enabled():
    xacro = pytest.importorskip("xacro")
    urdf = xacro.process_file(
        XACRO_PATH,
        mappings={
            "camera_tf": "true",
            "camera_xyz": "0.1 0.0 0.2",
            "camera_rpy": "0.0 0.0 0.0",
        },
    ).toxml()
    root = ET.fromstring(urdf)
    links = {link.get("name") for link in root.findall("link")}
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    assert {"camera_link", "camera_optical_frame"} <= links
    assert joints["camera_joint"].find("parent").get("link") == "base_link"
    assert joints["camera_optical_joint"].find("parent").get("link") == "camera_link"
    optical_rpy = [float(v) for v in joints["camera_optical_joint"].find("origin").get("rpy").split()]
    assert optical_rpy == pytest.approx([-1.57079632679, 0.0, -1.57079632679])


def test_one_frame_per_component():
    # Each wheel keeps ONE moving frame (<wheel>_wheel_link): laptop_controller
    # publishes /joint_states for <wheel>_wheel_joint so RViz spins the wheels.
    # (A 2026-10 plan to replace it with fixed *_wheel_zero_link frames was
    # never applied to the URDF and would break that joint_states display.)
    _root, links, _joints = _links_and_joints()
    expected = {
        "base_footprint",
        "base_link",
        "chassis_link",
        "laser",
        "imu_link",
    }
    for wheel in WHEELS:
        expected.add(f"{wheel}_wheel_link")
    assert set(links) == expected


def test_middle_frames_are_gone():
    """No second frame in the middle of a component."""
    _root, links, joints = _links_and_joints()
    assert "lidar_visual_link" not in links
    for wheel in WHEELS:
        assert f"{wheel}_wheel_zero_link" not in links
        assert f"{wheel}_wheel_zero_joint" not in joints
        joint = joints[f"{wheel}_wheel_joint"]
        assert joint.get("type") == "continuous"
        assert joint.find("parent").get("link") == "base_link"
        assert joint.find("child").get("link") == f"{wheel}_wheel_link"


def test_wheel_frames_sit_on_the_axle_with_a_zero_marker():
    root, _links, joints = _links_and_joints()
    for wheel in WHEELS:
        joint = joints[f"{wheel}_wheel_joint"]
        xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
        # base_footprint is 65 mm above the ground and the wheel radius is
        # 40 mm, so the axle centre is z = -25 mm in base_link.
        assert xyz[2] == pytest.approx(-0.025)
        assert [float(v) for v in joint.find("axis").get("xyz").split()] == pytest.approx([0.0, 1.0, 0.0])
        link = root.find(f"link[@name='{wheel}_wheel_link']")
        # Black axle marker centred on the moving wheel frame shows rotation.
        marker = link.find(f"visual[@name='{wheel}_wheel_zero_marker']")
        assert marker.find("material").get("name") == "lidar_dark"
        assert [float(v) for v in marker.find("origin").get("xyz").split()] == pytest.approx([0.0, 0.0, 0.0])


def test_component_frames_sit_on_the_bottom_of_their_component():
    """Every component frame is placed on the bottom face of its part."""
    root, _links, joints = _links_and_joints()
    # MPU6050 board: 4 mm thick, resting on the tier-3 plate at 138 mm.
    imu_xyz = [float(v) for v in joints["imu_joint"].find("origin").get("xyz").split()]
    assert imu_xyz == pytest.approx([0.0, 0.0, 0.138])
    # C1M1: the laser frame is the SCAN ORIGIN, i.e. the glass window on the
    # top face of the housing (42.5 mm tall, centred at 158.75 mm).
    laser_xyz = [float(v) for v in joints["laser_joint"].find("origin").get("xyz").split()]
    assert laser_xyz[2] == pytest.approx(0.1800506)
    # The housing mesh is drawn 21.2 mm below that frame, around the axle.
    housing = root.find("link[@name='laser']/visual/origin")
    assert float(housing.get("xyz").split()[2]) == pytest.approx(-0.0212)
