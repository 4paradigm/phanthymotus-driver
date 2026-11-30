# Build with driver files + common/ in the context (the build.sh convention).
# Use the established driver base; do not carry Core or its virtualenv.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
# The base image's apt source (mirrors.tencentyun.com) only resolves inside Tencent Cloud;
# same override as deep_robotics/s10_pro and chasing/qianjiao_p200_pro.
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports

# audio_msgs/AudioChunk (audio/pcm-16k) is built in a separate stage, as in deep_robotics/s10_pro.
FROM ${ROS_BASE_IMAGE} AS audio-msgs
ARG UBUNTU_MIRROR
RUN set -eu; package=python3-colcon-common-extensions; \
    if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
      find /etc/apt \( -name '*.list' -o -name '*.sources' \) -type f -exec sed -i \
        -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + && \
      apt-get update && apt-get install -y --no-install-recommends "$package" && rm -rf /var/lib/apt/lists/*; \
    fi
COPY audio_msgs/ /audio_ws/src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && cd /audio_ws && colcon build --packages-select audio_msgs && rm -rf build log src

FROM ${ROS_BASE_IMAGE}
ARG UBUNTU_MIRROR
WORKDIR /driver
RUN find /etc/apt \( -name '*.list' -o -name '*.sources' \) -type f -exec sed -i \
      -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + && \
    apt-get update && apt-get install -y --no-install-recommends alsa-utils && rm -rf /var/lib/apt/lists/*
COPY --from=audio-msgs /audio_ws/install /audio_ws/install
COPY requirements.txt /driver/rokae/helios/requirements.txt
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /driver/rokae/helios/requirements.txt
COPY common/__init__.py common/vendor_runtime.py common/logsafe.py /driver/common/
COPY __init__.py main.py device.py model.py feedback.py battery.py audio.py chassis_battery_pb2.py config.yaml driver.yaml /driver/rokae/helios/
COPY resource/ /driver/rokae/helios/resource/
COPY deploy/ /deploy/
ENV PYTHONPATH=/driver PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
RUN /bin/bash -c 'source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && python3 -c "import rclpy; from audio_msgs.msg import AudioChunk; from rokae.helios.battery import HeliosBattery; from rokae.helios.device import HeliosJoints; from rokae.helios.audio import HeliosMic, HeliosSpeaker"'
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && exec python3 -m rokae.helios.main"]
