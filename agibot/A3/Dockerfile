ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG A3_AIMDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/a3_aimdk-3.2.0-py3-none-any.whl
ARG A3_AIMDK_SHA256=2ce4ede82a5e82f4724414c0cb82f9966538b7232eef6cf70c96c1b6dd55edb4

# The robot publishes Jazzy ROS types. Keep the main participant on FastDDS so
# its type-hash negotiation matches the robot; the isolated domain-42 bridge
# also uses FastDDS in its child workers. The base image already provides the
# FastDDS RMW, so no extra apt package is needed here.

# A3 has no vendored msgs package to colcon-build (unlike X2's aimdk_msgs zip).
# Fetch the official AimDK wheel from COS at build time instead of committing a
# binary artifact to Git. ros2_plugin_proto remains built from this source tree.
# Camera conversion is performed by the host Jazzy relay in the deployed
# service. The driver uses Pillow only for the map PNGs from the A3 RPCs.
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
# vision_capture muxes H.264/AAC with ffmpeg.  The shared ros-base image only
# has unsigned apt sources, so ffmpeg comes from a sha256-pinned imageio-ffmpeg
# wheel instead: a self-contained linux/arm64 ffmpeg 9.0.2 build (BtbN, GPL,
# libx264 + native aac) that links only glibc >= 2.28.  av_recording.py locates
# it through imageio_ffmpeg.get_ffmpeg_exe().  The build fails if the hash
# differs or the binary lacks either encoder.
ARG IMAGEIO_FFMPEG_URL=https://files.pythonhosted.org/packages/1f/bb/215ed2738b3bc7ecfd2021d6017fcecfdd596615ff2ee4316e04ddd34868/imageio_ffmpeg-0.8.2-py3-none-manylinux_2_28_aarch64.whl
ARG IMAGEIO_FFMPEG_SHA256=adc2265a001ea60b92b11898c01e47a4d1f3ff8443d7d5992c8e907dbfe8da92
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${IMAGEIO_FFMPEG_URL}', '/tmp/imageio_ffmpeg-0.8.2-py3-none-manylinux_2_28_aarch64.whl')" && \
    echo "${IMAGEIO_FFMPEG_SHA256}  /tmp/imageio_ffmpeg-0.8.2-py3-none-manylinux_2_28_aarch64.whl" | sha256sum -c - && \
    pip3 install --no-cache-dir --no-deps /tmp/imageio_ffmpeg-0.8.2-py3-none-manylinux_2_28_aarch64.whl && \
    rm -f /tmp/imageio_ffmpeg-0.8.2-py3-none-manylinux_2_28_aarch64.whl && \
    python3 -c "import imageio_ffmpeg, subprocess; out = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-encoders'], check=True, capture_output=True, text=True).stdout; missing = [name for name in (' libx264 ', ' aac ') if name not in out]; assert not missing, f'ffmpeg lacks encoders {missing}'"
COPY common/ /work/common/
COPY main.py device.py spatial_cloud.py vision_capture.py av_recording.py media_collect.py latest_frames.py domain_bridge.py config.yaml driver.yaml /work/agibot/A3/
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
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; if [ \"${A3_JAZZY_RELAY:-0}\" = 1 ]; then python3 -c 'import sys; sys.path.insert(0, \"/work/agibot/A3\"); import main; main._select_profile()'; if ! /work/agibot/A3/jazzy_relay.sh start; then echo '[fatal] host Jazzy relay is required for A3 cameras; provision host Jazzy Python with numpy and cv2 before deployment' >&2; exit 1; fi; trap '/work/agibot/A3/jazzy_relay.sh stop || true' EXIT; fi; python3 -c 'from audio_msgs.msg import AudioCapture, AudioPlayback; print(\"[audio] audio_msgs AudioCapture/AudioPlayback available\", flush=True)' || { echo '[warn] A3 audio_msgs unavailable — mic/speaker degraded'; }; python3 -c 'from ros2_plugin_proto.msg import RosMsgWrapper; print(\"[ros2_plugin_proto] RosMsgWrapper available\", flush=True)' || { echo '[warn] ros2_plugin_proto unavailable — wrapper command cards degraded'; }; python3 -c 'from aimdk.protocol.hal.bms.hal_bms_channel_pb2 import BmsStateChannel; from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel; print(\"[a3_aimdk] 3.2.0 protobuf available\", flush=True)' || { echo '[warn] a3_aimdk protobuf import failed — battery/estop degraded'; }; python3 /work/agibot/A3/main.py"]
