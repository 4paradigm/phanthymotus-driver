#!/bin/bash
set -e

# The coordinator and its children select the numerical interpreter separately.
# The ROS entrypoint can prepend other directories before start.sh runs.
teleop_bin=/opt/a3-teleop/bin
export PATH="${PATH/$teleop_bin:/}"
source /opt/ros/humble/setup.bash
source /tmp/a3_ws/install/setup.bash

# 缺少官方 joint_msgs 时仍可使用预览和其他卡片。
joint_setup="${A3_JOINT_MSG_CACHE_ROOT:-/tmp}/a3_joint_msgs_ws/install/local_setup.bash"
if bash /work/agibot/A3/prepare_joint_msgs.sh && [ -f "$joint_setup" ]; then
    source "$joint_setup"
fi

if [ "${A3_JAZZY_RELAY:-0}" = 1 ]; then
    # 先检查驱动端口，再生成中继用的 DDS 配置，避免干扰已有实例。
    python3 -c '
import sys
sys.path.insert(0, "/work/agibot/A3")
import main
main._check_driver_port()
main._select_profile()
'
    if ! /work/agibot/A3/jazzy_relay.sh start; then
        echo '[fatal] host Jazzy relay is required for A3 cameras; provision host Jazzy Python with numpy and cv2 before deployment' >&2
        exit 1
    fi
    trap '/work/agibot/A3/jazzy_relay.sh stop || true' EXIT
fi

# 以下可选依赖只影响对应卡片。
python3 -c '
from audio_msgs.msg import AudioCapture, AudioPlayback
print("[audio] audio_msgs AudioCapture/AudioPlayback available", flush=True)
' || echo '[warn] A3 audio_msgs unavailable — mic/speaker degraded'

python3 -c '
from ros2_plugin_proto.msg import RosMsgWrapper
print("[ros2_plugin_proto] RosMsgWrapper available", flush=True)
' || echo '[warn] ros2_plugin_proto unavailable — wrapper command cards degraded'

python3 -c '
from aimdk.protocol.hal.bms.hal_bms_channel_pb2 import BmsStateChannel
from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel
print("[a3_aimdk] 3.2.0 protobuf available", flush=True)
' || echo '[warn] a3_aimdk protobuf import failed — battery/estop degraded'

# 信号会中断最外层 wait。转发后再次等待驱动完成清理，再由 EXIT 回收中继。
stop_driver() {
    trap '' TERM INT
    kill -TERM "$driver" 2>/dev/null || true
    wait "$driver"
    exit $?
}

/usr/bin/python3 /work/agibot/A3/main.py &
driver=$!
trap stop_driver TERM INT
wait "$driver"
