#!/bin/bash
# ============================================================================
# fastdds-discovery.sh — chay FastDDS Discovery Server tren WSL.
#
# The SSH TUN does not carry multicast reliably. All ROS participants therefore
# use this single, persistent unicast Discovery Server.
#
# Bind only to the WSL TUN address. The previous installed script bound
# 0.0.0.0:11811 while app.py and the Pi used 10.200.0.1:11812.
# ============================================================================
set -u
# ROS setup.bash references unset variables, so disable nounset only while
# sourcing it.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
# Must match every laptop and Pi participant.
export ROS_DOMAIN_ID=17
export ROS_LOCALHOST_ONLY=0
exec /opt/ros/humble/bin/fastdds discovery -i 0 -l 10.200.0.1 -p 11812
