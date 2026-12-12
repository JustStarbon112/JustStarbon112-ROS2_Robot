"""Pin the readable TF tree of the robot.

The operator has to recognise every sensor in RViz without guessing, so the
tree is deliberately small - exactly ONE frame per component:

* ``laser`` - the C1M1, frame on the bottom face of the housing.
* ``imu_link`` - the MPU6050 marker, frame on the bottom face of the board.
* ``*_wheel_zero_link`` - one frame per mecanum corner, on the tyre contact
  patch, 0 deg axis along the rolling direction.

* ``camera_link`` (+ ``camera_optical_frame``) - the USB camera, frame on the
  optical centre, black body like the C1M1 (ADR-019, measured pose ADR-018).

The ultrasonic stations have no frames of their own: they only added unnamed
axes in the middle of the robot.
The frames that used to sit in the middle of a component (the rotating wheel
link and the lidar housing link) were removed as well.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import math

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
        "ultrasonic_front",
        "ultrasonic_left",
        "ultrasonic_right",
        "ultrasonic_rear",
    ):
        assert removed not in links


def test_camera_frames_exist_by_default_with_measured_pose():
    """ADR-019: camera_link is a default component frame, black like the C1M1."""
    root, links, joints = _links_and_joints()
    assert {"camera_link", "camera_optical_frame"} <= set(links)
    joint = joints["camera_joint"]
    assert joint.find("parent").get("link") == "base_link"
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    rpy = [float(v) for v in joint.find("origin").get("rpy").split()]
    assert xyz == pytest.approx([0.1766, 0.0, 0.140])     # ADR-018 measured
    assert rpy == pytest.approx([0.0, 0.0, 0.0])          # ADR-022: camera_link = trục thân robot
    assert joints["camera_optical_joint"].find("parent").get("link") == "camera_link"
    optical_rpy = [float(v) for v in joints["camera_optical_joint"].find("origin").get("rpy").split()]
    # ADR-022: yaw hiệu chuẩn (ADR-014, 0.14415) nằm trong optical joint: (−π/2, 0, yaw − π/2)
    assert optical_rpy == pytest.approx([-1.57079632679, 0.0, 0.14415 - 1.57079632679])
    materials = {m.get("name") for m in root.findall("link[@name='camera_link']/visual/material")}
    assert materials == {"lidar_dark"}
    mesh = root.find("link[@name='camera_link']/visual/geometry/mesh").get("filename")
    assert mesh.endswith("camera_cad.stl")
    assert (PACKAGE_DIR / "meshes" / "camera_cad.stl").is_file()


def test_camera_pose_override_and_opt_out():
    xacro = pytest.importorskip("xacro")
    urdf = xacro.process_file(XACRO_PATH, mappings={"camera_xyz": "0.1 0.0 0.2",
                                                    "camera_rpy": "0.0 0.0 0.0"}).toxml()
    joint = ET.fromstring(urdf).find("joint[@name='camera_joint']")
    assert [float(v) for v in joint.find("origin").get("xyz").split()] == pytest.approx([0.1, 0.0, 0.2])
    off = ET.fromstring(xacro.process_file(XACRO_PATH, mappings={"camera_tf": "false"}).toxml())
    assert off.find("link[@name='camera_link']") is None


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
        "camera_link",
        "camera_optical_frame",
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
    # C1M1: the laser frame is the SCAN ORIGIN = middle of the scan window,
    # measured 250 mm above the floor (base_link + 65 mm); lid at 260 mm (ADR-018).
    laser_xyz = [float(v) for v in joints["laser_joint"].find("origin").get("xyz").split()]
    assert laser_xyz[2] == pytest.approx(0.185)  # ADR-018: measured scan plane
    # 42.5 mm CAD housing centred 10 mm − 21.25 mm below the frame (lid 10 mm above it).
    housing = root.find("link[@name='laser']/visual/origin")
    assert float(housing.get("xyz").split()[2]) == pytest.approx(-0.01125)


def test_default_camera_extrinsic_matches_measured_height_offset():
    """ADR-018: ống kính thấp hơn mặt quét LiDAR 45 mm (đo từ sàn 205 / 250 mm)."""
    from pathlib import Path

    import yaml

    from mecanum_robot.camera_lidar_autocal import DEFAULT_LASER_IN_BASE_XYZ
    data = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "camera_lidar_extrinsics.yaml").read_text())
    cam_z = data["camera_pose_base_link"]["xyz_m"][2]
    assert DEFAULT_LASER_IN_BASE_XYZ[2] - cam_z == pytest.approx(0.045, abs=0.005)


@pytest.mark.parametrize("launch_file", ["laptop.launch.py", "desktop.launch.py"])
def test_launch_files_quote_camera_pose(launch_file):
    """Regression (ADR-019): Command() shell-splits; pose values must be quoted."""
    src = (PACKAGE_DIR / "launch" / launch_file).read_text()
    assert "\" camera_xyz:='\", LaunchConfiguration(\"camera_xyz\"), \"'\"" in src
    assert "\" camera_rpy:='\", LaunchConfiguration(\"camera_rpy\"), \"'\"" in src


@pytest.mark.parametrize("xyz,rpy", [("", ""), ("0.1766 0 0.14", "0.0 -0.0 0.14415")])
def test_quoted_command_builds_urdf_with_spaces_and_negative_zero(xyz, rpy):
    launch = pytest.importorskip("launch")
    from launch.substitutions import Command, LaunchConfiguration
    pytest.importorskip("xacro")
    import shutil
    xacro_exe = shutil.which("xacro")
    if xacro_exe is None:
        pytest.skip("xacro executable not on PATH")
    cmd = Command([
        xacro_exe, " ", str(XACRO_PATH),
        " camera_tf:=", LaunchConfiguration("camera_tf"),
        " camera_xyz:='", LaunchConfiguration("camera_xyz"), "'",
        " camera_rpy:='", LaunchConfiguration("camera_rpy"), "'",
    ])
    context = launch.LaunchContext()
    context.launch_configurations.update({"camera_tf": "true", "camera_xyz": xyz, "camera_rpy": rpy})
    root = ET.fromstring(cmd.perform(context))
    origin = root.find("joint[@name='camera_joint']/origin")
    assert [float(v) for v in origin.get("xyz").split()] == pytest.approx([0.1766, 0.0, 0.14], abs=1e-3)
    assert [float(v) for v in origin.get("rpy").split()] == pytest.approx([0.0, 0.0, 0.0])   # ADR-022
    optical = root.find("joint[@name='camera_optical_joint']/origin")
    assert [float(v) for v in optical.get("rpy").split()] == pytest.approx(
        [-math.pi / 2, 0.0, 0.14415 - math.pi / 2])


def _origin_matrix(origin):
    from mecanum_robot.camera_lidar_autocal import pose_matrix
    xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
    return pose_matrix(xyz, rpy)


@pytest.mark.parametrize("rpy", ["0 0 0.14415", "0.02 -0.03 0.14415", "0.0 -0.0 -0.2"])
def test_camera_link_is_body_aligned_but_optical_pose_is_calibrated(rpy):
    """ADR-022: camera_link không xoay; base_link→camera_optical_frame = pose hiệu chuẩn · R_opt (như trước)."""
    import numpy as np
    xacro = pytest.importorskip("xacro")
    from mecanum_robot.camera_lidar_autocal import pose_matrix
    root = ET.fromstring(xacro.process_file(XACRO_PATH, mappings={"camera_rpy": rpy}).toxml())
    joints = {j.get("name"): j for j in root.findall("joint")}
    link = _origin_matrix(joints["camera_joint"].find("origin"))
    assert np.allclose(link[:3, :3], np.eye(3))
    got = link @ _origin_matrix(joints["camera_optical_joint"].find("origin"))
    calibrated = [float(v) for v in rpy.split()]
    expected = pose_matrix([0.1766, 0.0, 0.140], calibrated) @ pose_matrix([0, 0, 0], [-math.pi / 2, 0.0, -math.pi / 2])
    assert np.abs(got - expected).max() < 1e-8


def test_camera_visual_sits_on_tier3_plate_without_moving_frame():
    """Hình camera không bị tấm tầng 3 xuyên qua: đáy hình ≥ mặt trên tấm (CAD) và sát tấm (≤ 2 mm); trục giữ nguyên."""
    import numpy as np
    root, _links, joints = _links_and_joints()
    origin = root.find("link[@name='camera_link']/visual/origin")
    lift = float(origin.get("xyz").split()[2])
    cam_z = float(joints["camera_joint"].find("origin").get("xyz").split()[2])
    assert cam_z == pytest.approx(0.140)                     # trục vẫn ở tâm ống kính đo được

    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])

    def load(name):
        raw = (PACKAGE_DIR / "meshes" / name).read_bytes()
        return np.frombuffer(raw[84:], dtype=dt, count=int(np.frombuffer(raw[80:84], "<u4")[0]))

    cam = load("camera_cad.stl")["v"].reshape(-1, 3) / 1000.0
    body = load("complete_robot_rviz_body.stl")
    cent = body["v"].mean(axis=1) / 1000.0
    flat = (np.abs(body["n"][:, 2]) > 0.95) & (np.abs(cent[:, 1]) < 0.06) & (cent[:, 0] > 0.12) & (cent[:, 0] < 0.2)
    plate_top = cent[flat & (cent[:, 2] > 0.12) & (cent[:, 2] < 0.15), 2].max()
    bottom = cam_z + lift + cam[:, 2].min()
    assert bottom >= plate_top and bottom - plate_top <= 0.002
