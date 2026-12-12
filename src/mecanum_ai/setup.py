from glob import glob
import os
from setuptools import find_packages, setup

package_name = "mecanum_ai"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="quan",
    maintainer_email="quan@example.com",
    description="Laptop-only camera + LiDAR 3D perception (off by default)",
    license="MIT",
    entry_points={
        "console_scripts": [
            # depth_3d_node cần onnxruntime trong venv: launch gọi bằng python của venv.
            "camera_hub = mecanum_ai.camera_hub:main",
            "depth_3d = mecanum_ai.depth_3d_node:main",
            "scene_perception = mecanum_ai.scene_perception_node:main",
            "map_change = mecanum_ai.map_change_node:main",
            "ai_assistant = mecanum_ai.ai_assistant_node:main",
            "ai_voice = mecanum_ai.voice_node:main",
        ],
    },
)
