"""AMCL localisation on a saved map (map_server + amcl + lifecycle manager).

This never runs together with SLAM Toolbox: both publish the map -> odom
transform. The dashboard stops SLAM before starting this launch.
"""

import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from mecanum_robot.map_files import (
    is_occupancy_map_yaml,
    list_logical_maps,
    list_occupancy_maps,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("mecanum_robot")
    # Một nguồn sự thật: map vừa LƯU trong meta. Fallback bản occupancy mới nhất.
    meta_path = Path.home() / ".config" / "mecanum_robot" / "virtual_layer_meta.json"
    preferred = None
    try:
        preferred = Path(json.loads(meta_path.read_text(encoding="utf-8")).get("map_yaml", ""))
    except (OSError, ValueError, TypeError):
        pass
    maps_dir = Path.home() / "maps"
    # ADR-061: không bao giờ tự fallback sang `_preclean` chỉ vì nó mới hơn.
    # `_preclean` là baseline bất biến của lần clean, không phải map người dùng
    # vừa LƯU. Meta explicit vẫn được ưu tiên nếu không phải `_preclean`.
    preferred_ok = bool(
        preferred
        and preferred.is_file()
        and is_occupancy_map_yaml(preferred)
        and "_preclean" not in preferred.stem
    )
    if preferred_ok:
        default_map = str(preferred)
    else:
        logical = list_logical_maps(maps_dir)
        if logical:
            default_map = str(
                max(logical, key=lambda entry: Path(entry["path"]).stat().st_mtime)["path"]
            )
        else:
            # Fallback cuối cùng: không có bản normalized/base nào sống ⇒ dùng
            # _preclean nhưng in cảnh báo rõ ràng (không chọn lặng lẽ).
            preclean = [
                path for path in list_occupancy_maps(maps_dir, require_slam_base=False)
                if "_preclean" in path.stem
            ]
            if preclean:
                chosen = max(preclean, key=lambda path: path.stat().st_mtime)
                print(
                    f"[localization.launch] CẢNH BÁO: chỉ còn map _preclean ({chosen.name}); "
                    "hãy LƯU bản normalized trước khi vận hành.",
                    flush=True,
                )
                default_map = str(chosen)
            else:
                default_map = str(maps_dir / "mecanum_map.yaml")

    map_arg = DeclareLaunchArgument(
        "map", default_value=default_map,
        description="Full path to the saved map .yaml file to localise against",
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(share, "config", "nav2_params.yaml"),
        description="Nav2 parameter file shared by AMCL and the navigation stack",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "localization_stack.launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": "true",
        }.items(),
    )

    return LaunchDescription([map_arg, params_arg, use_sim_time_arg, localization])
