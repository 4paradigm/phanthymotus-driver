#!/bin/bash
# Process-local ROS settings only. Default is yaw-only.
set -e
umask 077
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
# Keep local ROS graph and data on loopback. The separate SDK readers use eth0.
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
exec python3 -B ./adam-standing.pyz --tls "$PWD/tls" "$@"
