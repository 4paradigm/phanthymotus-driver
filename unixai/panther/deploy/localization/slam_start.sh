#!/bin/bash

echo "slam Run: `date`" >> /tmp/log.txt
#todo.....

LOG_DIR="/home/unix_ai/slam"
LOG_KEEP_COUNT=5

mkdir -p "${LOG_DIR}"

rotate_log() {
    local log_file="$1"
    local index

    rm -f "${log_file}.$((LOG_KEEP_COUNT - 1))"
    for ((index = LOG_KEEP_COUNT - 2; index >= 1; index--)); do
        if [[ -f "${log_file}.${index}" ]]; then
            mv "${log_file}.${index}" "${log_file}.$((index + 1))"
        fi
    done
    if [[ -f "${log_file}" ]]; then
        mv "${log_file}" "${log_file}.1"
    fi
}

SLAM_LOG="${LOG_DIR}/slam.txt"
BT_LOG="${LOG_DIR}/bt.txt"
rotate_log "${SLAM_LOG}"
rotate_log "${BT_LOG}"

# 启动雷达
sleep 25
source /opt/ros/humble/setup.bash
source /home/unix_ai/work/controller/laser_sdk/install/setup.bash
ros2 launch bluesea2 vpc_lidar.launch params_file:=/opt/ros/humble/share/bluesea2/params/rear_lidar.yaml &
ros2 launch bluesea2 vpc_lidar.launch params_file:=/opt/ros/humble/share/bluesea2/params/front_lidar.yaml &

ros2 launch unix_nav_bringup mh3_bringup_launch.py slam:=false > "${SLAM_LOG}" &

ros2 launch unix_bt unix_bt_executor.launch.py > "${BT_LOG}" &
