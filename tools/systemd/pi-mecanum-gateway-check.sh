#!/usr/bin/env bash
# Restart only the Pi gateway if the container itself has stopped. Individual
# ROS nodes already use launch respawn; this timer must not restart healthy
# serial hardware merely because the SSH/DDS tunnel is temporarily unavailable.
set -euo pipefail

CONTAINER="mecanum_hardware_gateway"
SERVICE="pi-mecanum-gateway.service"

container_running() {
    [[ "$(docker inspect --format '{{.State.Running}}' "${CONTAINER}" 2>/dev/null || true)" == "true" ]]
}

if container_running; then
    # Docker --device pins the device node present when the container is
    # created. If a USB-UART adapter is unplugged/re-enumerated later, udev
    # recreates /dev/robot_esp32 but the running container may keep its stale
    # device binding while the bridge still reports the serial port open.
    # Compare the live udev node timestamp with the container creation time;
    # recreate only when the ESP32 node is newer. The 30-second systemd timer
    # then heals USB reconnects without restarting healthy IMU/LiDAR sessions.
    if [[ -e /dev/robot_esp32 ]]; then
        device_epoch="$(stat -Lc '%Z' /dev/robot_esp32 2>/dev/null || echo 0)"
        container_created="$(docker inspect --format '{{.Created}}' "${CONTAINER}" 2>/dev/null || true)"
        container_epoch="$(date -d "${container_created}" +%s 2>/dev/null || echo 0)"
        if [[ "${device_epoch}" =~ ^[0-9]+$ && "${container_epoch}" =~ ^[0-9]+$ ]] \
            && (( device_epoch > container_epoch )); then
            echo "[gateway-check] /dev/robot_esp32 was re-enumerated after container creation; rebinding USB device."
            systemctl reset-failed "${SERVICE}" >/dev/null 2>&1 || true
            systemctl restart "${SERVICE}"
            exit 0
        fi
    fi

    # Reconcile systemd state after a previous exit 137 without interrupting a
    # container which is already servicing the robot.
    if ! systemctl is-active --quiet "${SERVICE}"; then
        systemctl reset-failed "${SERVICE}" >/dev/null 2>&1 || true
        systemctl start "${SERVICE}"
    fi
    exit 0
fi

echo "[gateway-check] ${CONTAINER} is absent/stopped; restarting ${SERVICE}."
systemctl reset-failed "${SERVICE}" >/dev/null 2>&1 || true
systemctl restart "${SERVICE}"

for _ in $(seq 1 30); do
    if container_running; then
        echo "[gateway-check] ${CONTAINER} is running."
        exit 0
    fi
    sleep 1
done

echo "[gateway-check] ERROR: ${CONTAINER} did not start; inspect docker/systemd logs." >&2
exit 1
