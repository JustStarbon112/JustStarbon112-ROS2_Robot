#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
container_name=mecanum_hardware_gateway
image_name=mecanum-robot-humble:local

for device in /dev/robot_esp32 /dev/serial0 /dev/i2c-1; do
  if [[ ! -e "$device" ]]; then
    echo "ERROR: missing device $device" >&2
    echo "Run ./pi/setup_pi_host.sh, reboot the Pi, then check the USB/UART connections." >&2
    exit 2
  fi
done

# LiDAR is an optional sensor. Its absence must not prevent the independent
# ESP32, STM32 and I2C IMU services from starting in this gateway container.
lidar_enabled=true
if [[ -e /dev/robot_lidar ]]; then
  lidar_docker_args=(--device /dev/robot_lidar:/dev/robot_lidar)
else
  lidar_enabled=false
  lidar_docker_args=()
  echo "WARNING: /dev/robot_lidar is absent; starting ESP32/STM32/IMU without LiDAR."
fi

# The camera is opt-in and stays disabled by default, even if a camera is
# plugged in later. Enable it deliberately with --camera.
docker_args=()
camera_enabled=false
detach=false
for arg in "$@"; do
  case "$arg" in
    --camera) camera_enabled=true ;;
    --detach) detach=true ;;
    *) echo "ERROR: unknown option: $arg (use --camera and/or --detach)" >&2; exit 2 ;;
  esac
done

if [[ "$camera_enabled" == true ]]; then
  if [[ ! -e /dev/video0 ]]; then
    echo "ERROR: --camera was requested, but /dev/video0 is absent." >&2
    exit 2
  fi
  docker_args+=(--device /dev/video0:/dev/video0)
else
  echo "INFO: camera disabled (default). Use --camera only when you want it."
fi

# Optional detached mode is useful for remote recovery; the default remains
# attached so Ctrl+C in the operator's terminal stops the gateway as before.
if [[ "$detach" == true ]]; then
  docker_args+=(--detach)
fi

# Remove only this project's stale container from an earlier interrupted run.
docker rm -f "$container_name" >/dev/null 2>&1 || true

# Host networking + exclusive USB/UART devices mean only ONE gateway may run.
# A leftover test container (e.g. mecanum_peers_test) silently steals the
# ESP32/STM32 serial ports and the MIT port 8765, which shows up as bogus
# "ESP32 telemetry chưa hợp lệ" loops and a crash-looping mit_control_server.
for cid in $(docker ps -aq --filter "ancestor=$image_name"); do
  other_name="$(docker inspect -f '{{.Name}}' "$cid" | sed 's#^/##')"
  [[ "$other_name" == "$container_name" ]] && continue
  echo "WARNING: xoá gateway trùng '$other_name' (host network + USB là tài nguyên độc quyền)." >&2
  docker rm -f "$cid" >/dev/null 2>&1 || true
done

exec docker run --name "$container_name" \
  --restart unless-stopped \
  --log-driver json-file --log-opt max-size=10m --log-opt max-file=3 \
  --network host \
  --ipc host \
  --group-add dialout \
  --group-add video \
  --group-add input \
  --device-cgroup-rule='c 13:* rwm' \
  --device /dev/robot_esp32:/dev/robot_esp32 \
  --device /dev/serial0:/dev/serial0 \
  --device /dev/i2c-1:/dev/i2c-1 \
  "${lidar_docker_args[@]}" \
  "${docker_args[@]}" \
  -v /dev/input:/dev/input \
  -e ROS_DOMAIN_ID=17 \
  -e ROS_LOCALHOST_ONLY=0 \
  -e ROS_DISCOVERY_SERVER="${MECANUM_DISCOVERY_SERVER:-10.200.0.1:11812}" \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds/pi.xml \
  -v "$project_dir/src/mecanum_robot/config:/robot_config:ro" \
  -v "$project_dir/tools/fastdds:/fastdds:ro" \
  "$image_name" ros2 launch mecanum_robot robot.launch.py \
  "camera:=${camera_enabled}" "lidar:=${lidar_enabled}"
