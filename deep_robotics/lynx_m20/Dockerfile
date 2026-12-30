ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
FROM ${ROS_BASE_IMAGE} AS m20-base
# NumPy validates and samples dense PointCloud2 frames without a Python loop over points.
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-numpy python3-colcon-common-extensions ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*

# build.sh targets linux/arm64. The lock pins CPython 3.10 aarch64 wheels.
# Bundle the decoder so camera upgrades do not require a second download on the robot.
FROM m20-base AS camera-wheels
ARG PYPI_MIRROR=https://pypi.org/simple/
# Install strip only in the build stage if the ROS base does not provide it.
RUN command -v strip >/dev/null || (apt-get update && \
    apt-get install -y --no-install-recommends binutils && rm -rf /var/lib/apt/lists/*)
COPY requirements.arm64.lock /tmp/
RUN python3 -m pip install --root=/wheels --ignore-installed --no-cache-dir --no-compile \
        --only-binary=:all: --require-hashes -i ${PYPI_MIRROR} -r /tmp/requirements.arm64.lock && \
    find /wheels -type f \( -path '*/av/*.so' -o -path '*/yaml/*.so' \) \
        -exec strip --strip-unneeded {} +

FROM m20-base AS driver
ARG DEEP_ROBOTICS_MSG_REV=a0d1a29eec5c4db5a9107595bb51e3be8122b86c
ARG DEEP_ROBOTICS_MSG_SHA256=1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537
COPY --from=camera-wheels /wheels/ /
RUN python3 -B -c "import av, yaml; yaml.load('{}', Loader=yaml.CSafeLoader); av.Codec('h264', 'r'); av.Codec('hevc', 'r'); av.Codec('mjpeg', 'w')"
COPY deep-robotics-msg-${DEEP_ROBOTICS_MSG_REV}.zip /tmp/deep-robotics-msg.zip
RUN echo "${DEEP_ROBOTICS_MSG_SHA256}  /tmp/deep-robotics-msg.zip" | sha256sum -c - && \
    mkdir -p /lynx_m20_ws/src && \
    python3 -m zipfile -e /tmp/deep-robotics-msg.zip /tmp/deep-robotics-msg-unpacked && \
    mv /tmp/deep-robotics-msg-unpacked/deep-robotics-msg-${DEEP_ROBOTICS_MSG_REV} /lynx_m20_ws/src/deep-robotics-msg && \
    . /opt/ros/humble/setup.sh && cd /lynx_m20_ws && colcon build --packages-select drdds && \
    rm -rf /tmp/deep-robotics-msg.zip /tmp/deep-robotics-msg-unpacked
WORKDIR /work
COPY common/ /work/common/
COPY main.py device.py basic_server.py domain_bridge.py m20_model.py battery.py battery_plugin.py gas_sensor.py config.yaml driver.yaml fastdds-robot.xml.in /work/deep_robotics/lynx_m20/
COPY resource/ /work/deep_robotics/lynx_m20/resource/
COPY hikvision_camera.py hikvision_config.py hikvision_video.py /work/deep_robotics/lynx_m20/
COPY deploy/ /deploy/
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1 PYTHONPATH=/work
EXPOSE 15716
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /lynx_m20_ws/install/setup.bash && python3 /work/deep_robotics/lynx_m20/main.py"]
