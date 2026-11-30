ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE} AS message-build
ARG DEBIAN_FRONTEND=noninteractive
RUN set -- curl python3-colcon-common-extensions ros-humble-rosidl-default-generators \
      ros-humble-nav-msgs ros-humble-sensor-msgs; \
    if ! dpkg -s "$@" >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends "$@" && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /q1_ws
ARG Q1_SDK_URL=https://csdn-tos.primebot.com/qiyuan/2026/11/17/85d49c0e7740409ba067b09bcba57c94.zip
RUN curl -fsSL --retry 2 --connect-timeout 10 --max-time 300 "$Q1_SDK_URL" -o /tmp/q1-sdk.zip && \
    echo "29d14627da375b30da308fc82c9fdd454e9393ab6b97ca8b51aa6229afffcae8  /tmp/q1-sdk.zip" | sha256sum -c - && \
    python3 -m zipfile --extract /tmp/q1-sdk.zip /tmp/q1-sdk && mkdir -p src && \
    mv /tmp/q1-sdk/q1-sdk-v1.1.8.0/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.zip && \
    . /opt/ros/humble/setup.sh && \
    MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && \
    find install -type f -name '*.so' -exec strip --strip-unneeded {} + && rm -rf build log src
WORKDIR /audio_ws
COPY audio_msgs/ src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && \
    MAKEFLAGS=-j3 colcon build --packages-select audio_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && \
    find install -type f -name '*.so' -exec strip --strip-unneeded {} + && rm -rf build log src

FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN set -- libpulse0 pulseaudio-utils python3-yaml ros-humble-rosidl-default-runtime \
      ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp; \
    if ! dpkg -s "$@" >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends "$@" && rm -rf /var/lib/apt/lists/*; \
    fi
COPY --from=message-build /q1_ws/install/ /q1_ws/install/
COPY --from=message-build /audio_ws/install/ /audio_ws/install/
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py battery.py robot.py speaker.py pulse_playback.py volume_rpc.py config.yaml primebot/q1/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /q1_ws/install/local_setup.bash && source /audio_ws/install/local_setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
