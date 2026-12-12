from glob import glob
import os
from setuptools import find_packages, setup

package_name = "mecanum_robot"


def _files(pattern):
    """setuptools data_files cần file, không phải thư mục (assets/)."""
    return [path for path in glob(pattern) if os.path.isfile(path)]


SAS_WEB = "mecanum_robot/sas_map_editor_web"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "behavior_trees"), glob("behavior_trees/*.xml")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share", package_name, "meshes"), glob("meshes/*")),
        (os.path.join("share", package_name, "cad"), glob("cad/*")),
        (os.path.join("share", package_name, "reference"), glob("reference/*")),
        (os.path.join("share", package_name, "gazebo", "worlds"), glob("gazebo/worlds/*")),
        (os.path.join("share", package_name, "gazebo", "models", "mecanum_robot"), [
            "gazebo/models/mecanum_robot/model.config",
            "gazebo/models/mecanum_robot/model.sdf",
        ]),
        (os.path.join("share", package_name, "gazebo", "models", "mecanum_robot", "meshes"), glob("gazebo/models/mecanum_robot/meshes/*")),
        # ADR-093 — SAS Map Editor: bản web tĩnh, không build/npm.
        (os.path.join("share", package_name, "sas_map_editor"), _files(SAS_WEB + "/*")),
        (os.path.join("share", package_name, "sas_map_editor", "assets"), _files(SAS_WEB + "/assets/*")),
    ],
    package_data={"mecanum_robot": [
        "sas_map_editor_web/*",
        "sas_map_editor_web/assets/*",
    ]},
    install_requires=["setuptools", "pyserial", "PyYAML"],
    # tools/ holds helpers that are not ROS nodes (e.g. the Windows gamepad
    # sender used by the WSL2 UDP bridge); they ship with the source tree.
    zip_safe=True,
    maintainer="quan",
    maintainer_email="quan@example.com",
    description="Laptop control and Raspberry Pi I/O bridge for a Mecanum robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "hardware_bridge = mecanum_robot.hardware_bridge:main",
            "mit_control_server = mecanum_robot.mit_control_server:main",
            "controller = mecanum_robot.laptop_controller:main",
            "costmap_visualizer = mecanum_robot.costmap_visualizer:main",
            "camera = mecanum_robot.camera_node:main",
            "mpu6050 = mecanum_robot.mpu6050_node:main",
            "icm20948 = mecanum_robot.icm20948_node:main",
            "dashboard = mecanum_robot.app:main",
            "costmap_studio = mecanum_robot.nav2_costmap_studio.app:main",
            "gamepad = mecanum_robot.gamepad_node:main",
            "joy_bridge = mecanum_robot.joy_udp_bridge:main",
            "tunnel_watchdog = mecanum_robot.tunnel_watchdog:main",
            "scan_throttle = mecanum_robot.scan_throttle:main",
            "imu_timestamp_sync = mecanum_robot.imu_timestamp_sync:main",
            "rviz_mode_manager = mecanum_robot.rviz_mode_manager:main",
        ],
    },
)
