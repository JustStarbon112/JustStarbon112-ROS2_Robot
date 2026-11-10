#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# ROS setup scripts reference unset variables, so relax "set -u" while sourcing.
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$workspace_dir"
colcon build --symlink-install --event-handlers console_direct+

