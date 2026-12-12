#!/usr/bin/env bash
# Lưu bản đồ 3D cạnh map 2D (ADR-017): <target>_3d.bt (OctoMap) + <target>_3d.yaml/.pgm (vật cản 3D chiếu 2D).
# Dùng: scripts/save_map_3d.sh /đường/dẫn/map_không_đuôi      (cần octomap_server đang chạy)
set -uo pipefail
target="${1:?thiếu đường dẫn map (không đuôi)}"
ok=0
if timeout 20 ros2 run octomap_server octomap_saver_node --ros-args -p "octomap_path:=${target}_3d.bt" \
     >/tmp/save_map_3d_bt.log 2>&1 && [[ -s "${target}_3d.bt" ]]; then
  echo "OK ${target}_3d.bt"
else
  echo "LỖI lưu ${target}_3d.bt (xem /tmp/save_map_3d_bt.log)"; ok=1
fi
if timeout 20 ros2 run nav2_map_server map_saver_cli -t /map_3d_obstacles -f "${target}_3d" \
     --ros-args -p map_subscribe_transient_local:=false -p save_map_timeout:=10.0 \
     >/tmp/save_map_3d_grid.log 2>&1 && [[ -s "${target}_3d.yaml" ]]; then
  echo "OK ${target}_3d.yaml"
else
  echo "LỖI lưu ${target}_3d.yaml (xem /tmp/save_map_3d_grid.log)"; ok=1
fi
exit $ok
