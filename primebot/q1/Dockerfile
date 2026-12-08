ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN if ! command -v colcon >/dev/null || ! dpkg -s curl python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends curl python3-colcon-common-extensions python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /q1_ws
ARG Q1_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/q1-sdk-v1.1.8.0.zip
RUN curl -fsSL --retry 2 --connect-timeout 10 --max-time 300 "$Q1_SDK_URL" -o /tmp/q1-sdk.zip && \
    echo "29d14627da375b30da308fc82c9fdd454e9393ab6b97ca8b51aa6229afffcae8  /tmp/q1-sdk.zip" | sha256sum -c - && \
    python3 -m zipfile -e /tmp/q1-sdk.zip /tmp/q1-sdk && mkdir -p src && \
    mv /tmp/q1-sdk/q1-sdk-v1.1.8.0/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.zip
COPY motion_msgs/*.msg src/aimdk_msgs/msg/
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
ARG UBUNTU_MIRROR=https://mirrors.cloud.tencent.com/ubuntu-ports
RUN set -eu; set --; \
    if ! command -v ip >/dev/null || ! command -v ss >/dev/null; then set -- "$@" iproute2; fi; \
    if ! command -v arping >/dev/null || ! dpkg -s iputils-arping 2>/dev/null | grep -qx 'Status: install ok installed'; then \
      set -- "$@" iputils-arping; \
    fi; \
    if [ ! -x /usr/bin/setpriv ]; then set -- "$@" util-linux; fi; \
    if [ "$#" -gt 0 ]; then \
      sed -i "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" /etc/apt/sources.list; \
      apt-get update; \
      apt-get install -y --no-install-recommends "$@"; \
      rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /work
COPY deploy/service.yml deploy/entrypoint.sh /deploy/
COPY common/ common/
COPY main.py battery.py robot.py sdk_network.py ethernet_setup.py preset_postures.py preset_robot.py preset_acp.py config.yaml primebot/q1/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "/deploy/entrypoint.sh"]
