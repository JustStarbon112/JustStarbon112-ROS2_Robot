#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
pi_host="${MECANUM_PI_HOST:-quan@192.168.137.67}"
remote_dir="${MECANUM_PI_WORKSPACE:-/home/quan/DoAn_XeTuHanh_ROS2}"

rsync -av --delete \
  --exclude /build --exclude /install --exclude /log --exclude /.git \
  --exclude __pycache__ --exclude .pytest_cache \
  "$workspace_dir/" "$pi_host:$remote_dir/"

ssh "$pi_host" "/bin/bash -lc 'cd $remote_dir && docker build -f pi/Dockerfile -t mecanum-robot-humble:local .'"
echo "Deployed and built the I/O-only ROS 2 gateway on $pi_host:$remote_dir"
