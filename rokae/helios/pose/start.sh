#!/bin/bash
set -eo pipefail

# Source-built perception images and apt-based ROS images use different paths.
if [[ -f /opt/ros/humble/install/setup.bash ]]; then
    source /opt/ros/humble/install/setup.bash
else
    source /opt/ros/humble/setup.bash
fi
source /ros_ws/install/setup.bash
exec python3 /work/main.py
