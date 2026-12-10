#!/bin/bash
set -Ee -o pipefail

LOG_DIR="/home/unix_ai/slam"
LOG_KEEP_COUNT=5
LIDAR_MODE_FILE="/home/unix_ai/config/panther_lidar_mode"
PIDS=()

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

cleanup() {
    trap - EXIT INT TERM
    if ((${#PIDS[@]})); then
        kill -TERM "${PIDS[@]}" 2>/dev/null || true
        wait "${PIDS[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

LIDAR_MODE=$(cat "${LIDAR_MODE_FILE}" 2>/dev/null || printf 'front')
case "${LIDAR_MODE}" in
    front|dual) ;;
    *)
        echo "[panther-launcher] invalid lidar mode: ${LIDAR_MODE}" >&2
        exit 2
        ;;
esac

SLAM_LOG="${LOG_DIR}/slam.txt"
BT_LOG="${LOG_DIR}/bt.txt"
FRONT_LIDAR_LOG="${LOG_DIR}/lidar_front.txt"
REAR_LIDAR_LOG="${LOG_DIR}/lidar_rear.txt"
rotate_log "${SLAM_LOG}"
rotate_log "${BT_LOG}"
rotate_log "${FRONT_LIDAR_LOG}"
rotate_log "${REAR_LIDAR_LOG}"

# Wait for the chassis controller before starting the ROS graph.
sleep 25
source /opt/ros/humble/setup.bash
source /home/unix_ai/work/controller/laser_sdk/install/setup.bash

if [[ "${LIDAR_MODE}" == "dual" ]]; then
    ros2 launch bluesea2 vpc_lidar.launch \
        params_file:=/opt/ros/humble/share/bluesea2/params/rear_lidar.yaml \
        > "${REAR_LIDAR_LOG}" 2>&1 &
    PIDS+=("$!")
fi

ros2 launch bluesea2 vpc_lidar.launch \
    params_file:=/opt/ros/humble/share/bluesea2/params/front_lidar.yaml \
    > "${FRONT_LIDAR_LOG}" 2>&1 &
PIDS+=("$!")

ros2 launch unix_nav_bringup mh3_bringup_launch.py slam:=false \
    > "${SLAM_LOG}" 2>&1 &
PIDS+=("$!")

ros2 launch unix_bt unix_bt_executor.launch.py \
    > "${BT_LOG}" 2>&1 &
PIDS+=("$!")

# Keep a foreground main process for systemd. If any child exits, terminate
# the remaining process group and fail so systemd restarts the complete graph.
set +e
wait -n "${PIDS[@]}"
status=$?
set -e
if [[ ${status} -eq 0 ]]; then
    status=1
fi
echo "[panther-launcher] child process exited with ${status}; stopping process group" >&2
exit "${status}"
