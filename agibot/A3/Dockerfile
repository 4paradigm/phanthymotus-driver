ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG A3_AIMDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/a3_aimdk-3.2.0-py3-none-any.whl
ARG A3_AIMDK_SHA256=2ce4ede82a5e82f4724414c0cb82f9966538b7232eef6cf70c96c1b6dd55edb4

# `sshpass` + `openssh-client` are how sound_direction captures audio.  The
# ES7210 array is on the HDU (10.42.10.10) while this driver runs on the ADU,
# whose own sound cards are Tegra virtual PCM devices with nothing to capture,
# so the worker runs `arecord` on the unit that owns the device over SSH and
# reads raw PCM from its stdout -- the same capture path x-humanoid/tianyi2.0
# uses.  Nothing is installed on the HDU: sshd and arecord are already there.
# These are the only apt dependencies this image adds.
RUN apt-get update && \
    apt-get install -y --no-install-recommends openssh-client sshpass && \
    rm -rf /var/lib/apt/lists/*

# The robot publishes Jazzy ROS types. Keep the main participant on FastDDS so
# its type-hash negotiation matches the robot; the isolated domain-42 bridge
# also uses FastDDS in its child workers. The base image already provides the
# FastDDS RMW, so no extra apt package is needed here.

# A3 has no vendored msgs package to colcon-build (unlike X2's aimdk_msgs zip).
# Fetch the official AimDK wheel from COS at build time instead of committing a
# binary artifact to Git. ros2_plugin_proto remains built from this source tree.
# Camera conversion is performed by the host Jazzy relay in the deployed
# service, so image codec wheels are intentionally not installed in this image.
# A manually selected non-relay development run must provide numpy/OpenCV in
# that interpreter before using the local re-encoding fallback.
COPY requirements.txt /tmp/agibot-a3-requirements.txt
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${A3_AIMDK_URL}', '/tmp/a3_aimdk-3.2.0-py3-none-any.whl')" && \
    echo "${A3_AIMDK_SHA256}  /tmp/a3_aimdk-3.2.0-py3-none-any.whl" | sha256sum -c - && \
    pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl && \
    rm -f /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl
COPY audio_msgs/ /tmp/a3_ws/src/audio_msgs/
COPY ros2_plugin_proto/ /tmp/a3_ws/src/ros2_plugin_proto/
RUN cd /tmp/a3_ws && \
    if [ -f /opt/ros/jazzy/setup.sh ]; then . /opt/ros/jazzy/setup.sh; else . /opt/ros/humble/setup.sh; fi && \
    colcon build --packages-select audio_msgs ros2_plugin_proto --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf src build log

WORKDIR /work
COPY common/ /work/common/
COPY main.py device.py domain_bridge.py config.yaml driver.yaml /work/agibot/A3/
# sound_direction / direction_card must sit beside device.py: _sound_direction_plugin()
# imports `direction_card` as a flat module, and the worker subprocess is started
# with `/work/agibot/A3` on sys.path for the same reason.
COPY sound_direction.py direction_card.py /work/agibot/A3/
COPY zenoh_bridge.sh jazzy_relay.py jazzy_relay.sh /work/agibot/A3/
RUN chmod 0755 /work/agibot/A3/zenoh_bridge.sh /work/agibot/A3/jazzy_relay.sh
COPY resource/ /work/agibot/A3/resource/
# service.yml must be INSIDE the image (12th PR review): Agent Core extracts the
# deployment fragment from the driver image and merges it into the host's unified
# /opt/phanthy-motus/docker-compose.yml (README_dev deployment contract). Without
# this COPY the deployment silently falls back to legacy `docker run` — no host
# networking, no /agibot-devkit mount (so the wheel/ros2_plugin_proto CMD paths
# never run and the command cards stay withheld/degraded in production), no log
# rotation, no DDS profile.
COPY deploy/ /deploy/
# RCUTILS_COLORIZED_OUTPUT=0: rclpy logging must not emit ANSI color codes —
# logsafe scrubs them anyway, but the fleet contract (README_dev, 11 drivers)
# is to keep raw rclpy output plain so every consumer sees identical records.
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 PYTHONPATH=/work
EXPOSE 15719
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; if [ \"${A3_JAZZY_RELAY:-0}\" = 1 ]; then python3 -c 'import sys; sys.path.insert(0, \"/work/agibot/A3\"); import main; main._select_profile()'; if ! /work/agibot/A3/jazzy_relay.sh start; then echo '[fatal] host Jazzy relay is required for A3 cameras; provision host Jazzy Python with numpy and cv2 before deployment' >&2; exit 1; fi; trap '/work/agibot/A3/jazzy_relay.sh stop || true' EXIT; fi; python3 -c 'from audio_msgs.msg import AudioCapture, AudioPlayback; print(\"[audio] audio_msgs AudioCapture/AudioPlayback available\", flush=True)' || { echo '[warn] A3 audio_msgs unavailable — mic/speaker degraded'; }; python3 -c 'from ros2_plugin_proto.msg import RosMsgWrapper; print(\"[ros2_plugin_proto] RosMsgWrapper available\", flush=True)' || { echo '[warn] ros2_plugin_proto unavailable — wrapper command cards degraded'; }; python3 -c 'from aimdk.protocol.hal.bms.hal_bms_channel_pb2 import BmsStateChannel; from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel; print(\"[a3_aimdk] 3.2.0 protobuf available\", flush=True)' || { echo '[warn] a3_aimdk protobuf import failed — battery/estop degraded'; }; command -v sshpass >/dev/null && echo '[sound_direction] sshpass available' || echo '[warn] sshpass missing — sound_direction card withholds itself'; python3 /work/agibot/A3/main.py"]
