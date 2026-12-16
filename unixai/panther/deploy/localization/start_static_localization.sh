#!/bin/bash
set -eo pipefail

source /opt/ros/humble/setup.bash

MAP_YAML=$(cat /home/unix_ai/config/static_map.path)
AMCL_CONFIG=/home/unix_ai/config/amcl_formal.yaml

map_pid=
amcl_pid=

cleanup() {
  trap - EXIT INT TERM
  for pid in "${amcl_pid}" "${map_pid}"; do
    if [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 run nav2_map_server map_server --ros-args \
  -r __node:=static_map_server \
  -p yaml_filename:="${MAP_YAML}" \
  -p use_sim_time:=false &
map_pid=$!

for _ in $(seq 1 30); do
  if ros2 lifecycle get /static_map_server --no-daemon >/dev/null 2>&1; then
    break
  fi
  sleep 1
done
ros2 lifecycle set /static_map_server configure --no-daemon
ros2 lifecycle set /static_map_server activate --no-daemon

ros2 run nav2_amcl amcl --ros-args \
  -r __node:=amcl \
  --params-file "${AMCL_CONFIG}" \
  -p base_frame_id:=base_link \
  -p odom_frame_id:=odom \
  -p global_frame_id:=map \
  -p scan_topic:=/scan \
  -p tf_broadcast:=true \
  -r map:=/map \
  -r scan:=/scan &
amcl_pid=$!

for _ in $(seq 1 30); do
  if ros2 lifecycle get /amcl --no-daemon >/dev/null 2>&1; then
    break
  fi
  sleep 1
done
ros2 lifecycle set /amcl configure --no-daemon
ros2 lifecycle set /amcl activate --no-daemon

wait -n "${map_pid}" "${amcl_pid}"
