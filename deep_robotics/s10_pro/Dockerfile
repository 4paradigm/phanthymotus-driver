ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports
ARG S10_DEPTH_MODEL_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/vision/yolo26n-depth/onnx/yolo26n-depth.onnx
FROM ${ROS_BASE_IMAGE} AS drdds-builder
ARG UBUNTU_MIRROR
RUN set -eu; package=python3-colcon-common-extensions; \
    if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
        find /etc/apt \( -name '*.list' -o -name '*.sources' \) -type f -exec sed -i \
            -e "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" \
            -e "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + && \
        apt-get update && apt-get install -y --no-install-recommends "$package" && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /s10_pro_ws
COPY resource/deep-robotics-msg/ /s10_pro_ws/src/deep-robotics-msg/
COPY resource/audio_msgs/ /s10_pro_ws/src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && cd /s10_pro_ws && colcon build --packages-select drdds audio_msgs && rm -rf build log src
COPY depth_kernels.cpp /tmp/s10_depth_kernels.cpp
# The pinned ROS base installs build-essential, including g++.
RUN g++ -std=c++17 -O3 -shared -fPIC /tmp/s10_depth_kernels.cpp -o /tmp/_depth_kernels.so

FROM ${ROS_BASE_IMAGE} AS runtime-dependencies
ARG UBUNTU_MIRROR
ARG PYPI_MIRROR=https://pypi.org/simple/
RUN set -eu; missing=""; \
    for package in alsa-utils ca-certificates ffmpeg openssh-client python3-pip ros-humble-rmw-fastrtps-cpp sshpass; do \
        if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
            missing="$missing $package"; \
        fi; \
    done; \
    if [ -n "$missing" ]; then \
        find /etc/apt \( -name '*.list' -o -name '*.sources' \) -type f -exec sed -i \
            -e "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" \
            -e "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + && \
        apt-get update && apt-get install -y --no-install-recommends $missing && rm -rf /var/lib/apt/lists/*; \
    fi
COPY --from=drdds-builder /s10_pro_ws/install/ /s10_pro_ws/install/
COPY requirements.txt /tmp/s10-pro-requirements.txt
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/s10-pro-requirements.txt && rm /tmp/s10-pro-requirements.txt
WORKDIR /work

FROM runtime-dependencies AS model-builder
ARG S10_DEPTH_MODEL_URL
COPY requirements-build.txt /tmp/s10-pro-build-requirements.txt
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/s10-pro-build-requirements.txt \
    && rm /tmp/s10-pro-build-requirements.txt
COPY monocular_depth.py /work/deep_robotics/s10_pro/
RUN python3 /work/deep_robotics/s10_pro/monocular_depth.py \
        --download-url "${S10_DEPTH_MODEL_URL}" --output /tmp/source-model.onnx
RUN python3 -m deep_robotics.s10_pro.monocular_depth --source-model /tmp/source-model.onnx

FROM runtime-dependencies
COPY --from=model-builder /work/deep_robotics/s10_pro/resource/models/ /work/deep_robotics/s10_pro/resource/models/
COPY common/ /work/common/
COPY main.py device.py camera_imu.py display_odometry.py odom_state.py basic_server.py chassis_settings.py domain_bridge.py ros_runtime.py loco_servo.py spatial.py media_workers.py undistortion.py cloud_relay.py front_depth.py depth_projection.py depth_fusion.py monocular_depth.py cpu_kernels.py audio.py vision_capture.py av_recording.py media_collect.py config.yaml driver.yaml /work/deep_robotics/s10_pro/
COPY --from=drdds-builder /tmp/_depth_kernels.so /work/deep_robotics/s10_pro/_depth_kernels.so
# PYTHONPATH before the gates, so a later WORKDIR change fails the build here
# instead of at the first recording.
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1 PYTHONPATH=/work
RUN python3 -c 'from deep_robotics.s10_pro.cpu_kernels import AVAILABLE; assert AVAILABLE, "native depth kernels failed to load"'
# vision_capture encodes H.264/AAC with the binary common.ffmpeg resolves,
# which on this image is the apt ffmpeg installed above.
RUN python3 -c "from common.ffmpeg import ffmpeg_executable; import subprocess; exe = ffmpeg_executable(); assert exe, 'no ffmpeg found (imageio-ffmpeg wheel or PATH)'; out = subprocess.run([exe, '-hide_banner', '-encoders'], check=True, capture_output=True, text=True).stdout; missing = [name for name in (' libx264 ', ' aac ') if name not in out]; assert not missing, f'ffmpeg lacks encoders {missing}'"
COPY resource/S10_kinematic.urdf /work/deep_robotics/s10_pro/resource/S10_kinematic.urdf
COPY resource/ssh_known_hosts /work/deep_robotics/s10_pro/resource/ssh_known_hosts
COPY resource/calibration/ /work/deep_robotics/s10_pro/resource/calibration/
COPY deploy/ /deploy/
EXPOSE 15745
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /s10_pro_ws/install/setup.bash && python3 /work/deep_robotics/s10_pro/main.py"]
