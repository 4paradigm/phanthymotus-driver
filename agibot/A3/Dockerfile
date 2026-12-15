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
COPY requirements-teleop.txt /tmp/agibot-a3-teleop-requirements.txt
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${A3_AIMDK_URL}', '/tmp/a3_aimdk-3.2.0-py3-none-any.whl')" && \
    echo "${A3_AIMDK_SHA256}  /tmp/a3_aimdk-3.2.0-py3-none-any.whl" | sha256sum -c - && \
    pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl && \
    rm -f /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl
# ros-base lacks Pinocchio, Coal and EigenPy. These 14 locked packages are the
# runtime dependencies of pin on CPython 3.10/arm64. Discard bundled C++ headers
# in the install layer; FK/IK uses the prebuilt Python extensions and libraries.
RUN python3 -m pip install --no-cache-dir --require-hashes --only-binary=:all: -i ${PYPI_MIRROR} \
      -r /tmp/agibot-a3-teleop-requirements.txt && \
    rm -rf /usr/local/lib/python3.10/dist-packages/cmeel.prefix/include && \
    python3 -m pip check && rm -f /tmp/agibot-a3-teleop-requirements.txt
COPY audio_msgs/ /tmp/a3_ws/src/audio_msgs/
COPY ros2_plugin_proto/ /tmp/a3_ws/src/ros2_plugin_proto/
RUN cd /tmp/a3_ws && \
    if [ -f /opt/ros/jazzy/setup.sh ]; then . /opt/ros/jazzy/setup.sh; else . /opt/ros/humble/setup.sh; fi && \
    colcon build --packages-select audio_msgs ros2_plugin_proto --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf src build log

WORKDIR /work
# vision_capture muxes H.264/AAC with ffmpeg.  The shared ros-base image only
# has unsigned apt sources, so ffmpeg comes from the imageio-ffmpeg wheel pinned
# by hash in requirements.media.lock (see that file).  pip fetches it from the
# same ${PYPI_MIRROR} as the other wheels and --require-hashes refuses any file
# whose sha256 differs.  av_recording.py locates the binary through
# imageio_ffmpeg.get_ffmpeg_exe(); the build fails if it lacks either encoder.
COPY requirements.media.lock /tmp/agibot-a3-requirements.media.lock
RUN pip3 install --no-cache-dir --no-deps --require-hashes --only-binary=:all: \
        --progress-bar off -i ${PYPI_MIRROR} -r /tmp/agibot-a3-requirements.media.lock && \
    rm -f /tmp/agibot-a3-requirements.media.lock && \
    python3 -c "import imageio_ffmpeg, subprocess; out = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-encoders'], check=True, capture_output=True, text=True).stdout; missing = [name for name in (' libx264 ', ' aac ') if name not in out]; assert not missing, f'ffmpeg lacks encoders {missing}'"
COPY common/ /work/common/
COPY main.py device.py cameras.py spatial_cloud.py vision_capture.py av_recording.py media_collect.py latest_frames.py domain_bridge.py skill_state.py config.yaml driver.yaml /work/agibot/A3/
COPY teleop_bridge.py teleop_card.py teleop_executor.py teleop_kinematics.py teleop_local_ik.py teleop_mapping.py teleop_output.py teleop_pipeline.py teleop_process.py teleop_selfcheck.py teleop_session.py teleop_trace.py teleop_worker.py /work/agibot/A3/
COPY teleop_motion_player.py teleop_replay.py teleop_speed.py teleop_trajectory.py teaching.py prepare_joint_msgs.sh /work/agibot/A3/
COPY skill_workbench/ /work/agibot/A3/skill_workbench/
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
RUN /bin/bash -c 'set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; python3 -m agibot.A3.teleop_selfcheck --image'
EXPOSE 15719
# Forward stop to the driver and wait for stop_all before the relay EXIT trap.
# A trapped signal interrupts Bash's initial wait, so the handler waits again.
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; joint_setup=\"${A3_JOINT_MSG_CACHE_ROOT:-/tmp}/a3_joint_msgs_ws/install/local_setup.bash\"; if bash /work/agibot/A3/prepare_joint_msgs.sh && [ -f \"$joint_setup\" ]; then source \"$joint_setup\"; fi; if [ \"${A3_JAZZY_RELAY:-0}\" = 1 ]; then python3 -c 'import sys; sys.path.insert(0, \"/work/agibot/A3\"); import main; main._check_driver_port(); main._select_profile()'; if ! /work/agibot/A3/jazzy_relay.sh start; then echo '[fatal] host Jazzy relay is required for A3 cameras; provision host Jazzy Python with numpy and cv2 before deployment' >&2; exit 1; fi; trap '/work/agibot/A3/jazzy_relay.sh stop || true' EXIT; fi; python3 -c 'from audio_msgs.msg import AudioCapture, AudioPlayback; print(\"[audio] audio_msgs AudioCapture/AudioPlayback available\", flush=True)' || { echo '[warn] A3 audio_msgs unavailable — mic/speaker degraded'; }; python3 -c 'from ros2_plugin_proto.msg import RosMsgWrapper; print(\"[ros2_plugin_proto] RosMsgWrapper available\", flush=True)' || { echo '[warn] ros2_plugin_proto unavailable — wrapper command cards degraded'; }; python3 -c 'from aimdk.protocol.hal.bms.hal_bms_channel_pb2 import BmsStateChannel; from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel; print(\"[a3_aimdk] 3.2.0 protobuf available\", flush=True)' || { echo '[warn] a3_aimdk protobuf import failed — battery/estop degraded'; }; python3 /work/agibot/A3/main.py & driver=$!; trap 'trap \"\" TERM INT; kill -TERM \"$driver\" 2>/dev/null || true; wait \"$driver\"; exit $?' TERM INT; wait \"$driver\""]
