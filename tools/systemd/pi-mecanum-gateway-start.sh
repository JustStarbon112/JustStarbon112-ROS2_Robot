#!/usr/bin/env bash
# Ensure the Pi I/O gateway container exists and is running.
set -euo pipefail

PROJECT_DIR="/home/quan/DoAn_XeTuHanh_ROS2"
CONTAINER="mecanum_hardware_gateway"

if docker inspect "${CONTAINER}" >/dev/null 2>&1; then
    running="$(docker inspect --format '{{.State.Running}}' "${CONTAINER}")"
    if [[ "${running}" == "true" ]]; then
        docker update --restart unless-stopped "${CONTAINER}" >/dev/null
        echo "[gateway-start] ${CONTAINER} already running."
        exit 0
    fi
fi

cd "${PROJECT_DIR}"
exec ./start_gateway.sh --detach
