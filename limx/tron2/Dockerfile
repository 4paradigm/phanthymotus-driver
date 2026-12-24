ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports
FROM ${ROS_BASE_IMAGE} AS ros-base
USER root
ARG UBUNTU_MIRROR
# The base mirror is only reachable inside Tencent Cloud.
RUN find /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) \
    -exec sed -i -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} +

FROM ros-base AS audio-msgs
RUN package=python3-colcon-common-extensions; \
    if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
      apt-get update && apt-get install -y --no-install-recommends "$package" && rm -rf /var/lib/apt/lists/*; \
    fi
COPY audio_msgs/ /audio_ws/src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && cd /audio_ws && colcon build --packages-select audio_msgs

FROM ros-base
ARG PYPI_MIRROR
WORKDIR /work
RUN set -eu; missing=""; \
    for package in python3-pip ca-certificates alsa-utils; do \
        if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
            missing="$missing $package"; \
        fi; \
    done; \
    if [ -n "$missing" ]; then \
        apt-get update && apt-get install -y --no-install-recommends $missing && rm -rf /var/lib/apt/lists/*; \
    fi
COPY requirements.txt /tmp/tron2-requirements.txt
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/tron2-requirements.txt
COPY --from=audio-msgs /audio_ws/install /audio_ws/install
COPY common/ /work/common/
COPY main.py device.py audio.py vendor.py arm_servo.py stand.py sit_down.py walk.py state.py reset.py workbench.py skeleton.py completion.py trajectory.py pose.py head.py gripper.py camera.py vision_capture.py depth_camera.py ros2.py check.py config.yaml driver.yaml /work/
COPY head_follow/__init__.py head_follow/client.py head_follow/engine.py head_follow/runtime.py /work/head_follow/
COPY head_follow/servo.py /work/head_follow/
COPY pick_place/ /work/pick_place/
COPY resource/ /work/resource/
COPY deploy/ /deploy/
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0
ENV PYTHONPATH=/work
ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV ROS_LOG_DIR=/tmp/ros-log
# Import from the actual /work image layout; no robot or DDS participant is opened.
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && python3 -c 'import main, device, vendor, state, workbench, ros2, rclpy; import audio; from audio_msgs.msg import AudioChunk; import head_follow.engine, head_follow.runtime; import vision_capture, PIL.Image, depth_camera, pick_place.geometry, pick_place.inputs, pick_place.motion, pick_place.press; from std_msgs.msg import String; from sensor_msgs.msg import CompressedImage'"
EXPOSE 15791
STOPSIGNAL SIGTERM
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && exec python3 /work/main.py"]
