#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash
source /q1_ws/install/setup.bash

exec "$@"
