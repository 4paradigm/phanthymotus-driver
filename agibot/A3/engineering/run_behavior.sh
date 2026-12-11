#!/usr/bin/env bash
# Engineering container only. Load a real installed joint_msgs package before
# ROS starts; never invent message fields or install anything on the robot host.
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  exec python3 -m agibot.A3.teleop_behavior --help
fi
# ROS setup references optional variables; do not run it under nounset.
set +u
source /opt/ros/humble/setup.bash
source /tmp/a3_ws/install/setup.bash
if [[ -f /tmp/a3_joint_msgs_ws/install/setup.bash ]]; then
  source /tmp/a3_joint_msgs_ws/install/setup.bash
fi
set -u

check_joint_type() {
  python3 -c 'from rosidl_runtime_py.utilities import get_message; from rclpy.type_support import check_for_type_support; check_for_type_support(get_message("joint_msgs/msg/JointCommand"))'
}

if ! check_joint_type >/dev/null 2>&1; then
  mapfile -t candidates < <(find /opt/agibot /agibot-devkit -maxdepth 9 \
    -path '*/share/ament_index/resource_index/packages/joint_msgs' -type f 2>/dev/null || true)
  loaded=0
  for marker in "${candidates[@]}"; do
    prefix="${marker%/share/ament_index/resource_index/packages/joint_msgs}"
    if [[ -f "$prefix/local_setup.bash" ]]; then
      # ROS setup scripts may access optional unset variables.
      set +u
      source "$prefix/local_setup.bash"
      set -u
      if check_joint_type >/dev/null 2>&1; then
        loaded=1
        break
      fi
    fi
  done
  if [[ "$loaded" != 1 ]]; then
    printf '%s\n' 'joint_msgs official type support unavailable/incompatible. No output enabled.' >&2
    check_joint_type >&2 || true
    exit 42
  fi
fi
if [[ "${1:-}" == "--check-types" ]]; then
  exec python3 -c 'import json,sys; from rosidl_runtime_py.utilities import get_message; from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel; kind=get_message("joint_msgs/msg/JointCommand"); from rclpy.type_support import check_for_type_support; check_for_type_support(kind); print(json.dumps({"python":sys.version,"pnc_message":kind.__module__,"pnc_type_support_loaded":True,"estop_message":EmergencyStateChannel.DESCRIPTOR.full_name,"output_started":False},indent=2))'
fi
exec python3 -m agibot.A3.teleop_behavior "$@"
