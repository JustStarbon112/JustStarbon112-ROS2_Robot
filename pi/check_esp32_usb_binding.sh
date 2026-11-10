#!/usr/bin/env bash
# Docker can retain an old --device bind when the ESP32 USB-UART is
# re-enumerated. Run from the Pi user's cron once per minute; only recreate
# this project's gateway when udev's current device node is newer than the
# running container.
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
container="mecanum_hardware_gateway"

[[ "$(docker inspect --format '{{.State.Running}}' "$container" 2>/dev/null || true)" == "true" ]] || exit 0
[[ -e /dev/robot_esp32 ]] || exit 0

device_epoch="$(stat -Lc '%Z' /dev/robot_esp32 2>/dev/null || echo 0)"
container_created="$(docker inspect --format '{{.Created}}' "$container" 2>/dev/null || true)"
container_epoch="$(date -d "$container_created" +%s 2>/dev/null || echo 0)"
[[ "$device_epoch" =~ ^[0-9]+$ && "$container_epoch" =~ ^[0-9]+$ ]] || exit 0
(( device_epoch > container_epoch )) || exit 0

exec 9>/tmp/mecanum-esp32-usb-rebind.lock
flock -n 9 || exit 0
# Recheck after acquiring the lock in case another recovery just recreated it.
container_created="$(docker inspect --format '{{.Created}}' "$container" 2>/dev/null || true)"
container_epoch="$(date -d "$container_created" +%s 2>/dev/null || echo 0)"
(( device_epoch > container_epoch )) || exit 0

logger -t mecanum-esp32-rebind "/dev/robot_esp32 was re-enumerated; recreating the gateway device bind"
cd "$project_dir"
./start_gateway.sh --detach
