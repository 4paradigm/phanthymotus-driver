ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu

FROM ${ROS_BASE_IMAGE} AS interface-builder
ARG ROS_APT_MIRROR
RUN . /etc/os-release && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros2-archive-keyring.gpg] ${ROS_APT_MIRROR} ${UBUNTU_CODENAME} main" > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions cmake build-essential ros-humble-sensor-msgs python3-pip && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /panther_ws
COPY vendor/unix_msgs/ /panther_ws/src/unix_msgs/
COPY vendor/audio_msgs/ /panther_ws/src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && colcon build --packages-select unix_msgs audio_msgs --merge-install
COPY requirements-arm-collision.txt /panther_ws/
ARG PANTHER_PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
RUN (python3 -m pip --isolated download --index-url "${PANTHER_PYPI_MIRROR}" \
        --timeout 30 --retries 2 --no-cache-dir --only-binary=:all: --no-deps --require-hashes \
        --dest /panther-wheels -r requirements-arm-collision.txt || \
      python3 -m pip --isolated download --index-url https://pypi.org/simple \
        --timeout 60 --retries 2 --no-cache-dir --only-binary=:all: --no-deps --require-hashes \
        --dest /panther-wheels -r requirements-arm-collision.txt) && \
    python3 -m pip --isolated install --no-index --find-links /panther-wheels \
      --only-binary=:all: --no-deps --require-hashes --target /panther-fcl \
      -r requirements-arm-collision.txt

FROM ${ROS_BASE_IMAGE}
ARG ROS_APT_MIRROR
RUN . /etc/os-release && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros2-archive-keyring.gpg] ${ROS_APT_MIRROR} ${UBUNTU_CODENAME} main" > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y --no-install-recommends \
      python3-yaml \
      systemd \
      util-linux \
      pulseaudio-utils \
      ros-humble-rmw-cyclonedds-cpp \
      ros-humble-rmw-fastrtps-cpp \
      ros-humble-control-msgs \
      ros-humble-controller-manager-msgs \
      ros-humble-diagnostic-msgs \
      ros-humble-geometry-msgs \
      ros-humble-lifecycle-msgs \
      ros-humble-rcl-interfaces \
      ros-humble-nav-msgs \
      ros-humble-nav2-msgs \
      ros-humble-std-srvs \
      ros-humble-tf2-ros \
      ros-humble-sensor-msgs \
      ros-humble-std-msgs \
      ros-humble-trajectory-msgs && \
    rm -rf /var/lib/apt/lists/*

# Keep OpenCV's large multimedia dependency graph in its own apt transaction.
# On x86_64 -> arm64 QEMU builds, libc-bin's post-install trigger has crashed
# after the combined install; do not mask apt/dpkg failures.
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-numpy python3-opencv && \
    rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends python3-scipy && \
    rm -rf /var/lib/apt/lists/*

# FFmpeg is only here for vision_capture.record_video (silent H.264 MP4);
# python3-opencv cannot write H.264 on this base. It is Panther-only and
# installed without recommends, with apt lists removed in the same layer.
# Keep the known-good OpenCV transaction unchanged: adding FFmpeg to it
# crashed the libc-bin trigger under ARM64 emulation. Check the encoder in
# the final runtime environment so a build without H.264 support fails here.
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg && \
    ffmpeg -nostdin -v error -f lavfi -i color=size=16x16 -frames:v 1 \
      -an -c:v libx264 -threads 1 -f mp4 -y /tmp/panther-encoder.mp4 && \
    test -s /tmp/panther-encoder.mp4 && rm /tmp/panther-encoder.mp4 && \
    rm -rf /var/lib/apt/lists/*

# Runtime dependencies deliberately come from Ubuntu/ROS apt packages. This
# avoids duplicate pip NumPy/OpenCV wheels and keeps their ABI aligned with ROS.
# nav-msgs is required for the /odom Odometry subscription; removing the
# navigation card did not remove that message dependency. util-linux supplies
# nsenter; systemd supplies the systemctl/systemd-run clients used to manage the
# owned transient camera unit after entering the host namespaces.

COPY --from=interface-builder /panther_ws/install /panther_ws/install
WORKDIR /work
COPY common/ /work/common/
COPY main.py device.py plugins.py contracts.py core_bridge.py camera.py stereo_camera.py audio.py controlled_spatial.py spatial_map.py spatial_inputs.py base_servo.py joint_display.py panther_media.py config.yaml driver.yaml /work/
COPY arm_collision.py /work/
COPY --from=interface-builder /panther-fcl /opt/panther-fcl
RUN PYTHONPATH=/opt/panther-fcl python3 -c 'import fcl, scipy; fcl.Sphere(0.01)'
COPY resource/panther.urdf /work/resource/panther.urdf
COPY resource/cyclonedds-muzzle.xml /work/resource/cyclonedds-muzzle.xml
COPY entrypoint.sh /work/entrypoint.sh
COPY deploy/ /deploy/
RUN chmod 0755 /work/entrypoint.sh

ENV PYTHONPATH=/work:/opt/panther-fcl
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0
EXPOSE 15792
CMD ["/work/entrypoint.sh"]
