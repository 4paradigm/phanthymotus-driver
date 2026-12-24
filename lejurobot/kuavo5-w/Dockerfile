ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG UBUNTU_APT_MIRROR=

# ros-base provides pip; only install missing ROS2 runtime packages.
# ROS1 geometry_msgs is encoded as JSON by rosbridge, not imported locally.
RUN set -eu; missing=""; \
    for package in ros-humble-rmw-fastrtps-cpp ros-humble-std-msgs ros-humble-sensor-msgs openssh-client sshpass; do \
        if ! dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -q 'install ok installed'; then \
            missing="$missing $package"; \
        fi; \
    done; \
    if [ -n "$missing" ]; then \
        if [ -n "${UBUNTU_APT_MIRROR}" ]; then \
            sed -i "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_APT_MIRROR}|g" /etc/apt/sources.list; \
        fi; \
        apt-get update && apt-get install -y --no-install-recommends $missing && \
        rm -rf /var/lib/apt/lists/*; \
    fi
COPY requirements.txt /work/requirements.txt
# ROS base revisions may already provide distro PyYAML without pip metadata.
# Reuse an importable copy rather than layering a redundant pip installation.
# Keep all dependency declarations (including websocket-client) in requirements.
RUN set -eu; \
    if python3 -c 'import yaml'; then \
        grep -v '^pyyaml$' /work/requirements.txt > /tmp/kuavo-requirements.txt; \
    else \
        cp /work/requirements.txt /tmp/kuavo-requirements.txt; \
    fi; \
    pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/kuavo-requirements.txt; \
    rm /tmp/kuavo-requirements.txt; \
    python3 -c 'import yaml, websocket'
# vision_capture only needs the executable. The self-contained ARM64 wheel
# avoids installing Ubuntu's graphics stack on a headless robot.
# The validated ARM64 ros-base digest (see README) has no FFmpeg/libx264.
# Share A3's pinned standalone encoder to keep versions and build features aligned.
COPY common/requirements.media.lock /tmp/kuavo-requirements.media.lock
RUN set -eu; \
    pip3 install --no-cache-dir --no-deps --only-binary=:all: --require-hashes \
        -i ${PYPI_MIRROR} -r /tmp/kuavo-requirements.media.lock; \
    rm /tmp/kuavo-requirements.media.lock; \
    python3 -c "import imageio_ffmpeg, subprocess; subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-nostdin', '-v', 'error', '-f', 'lavfi', '-i', 'color=size=16x16', '-frames:v', '1', '-c:v', 'libx264', '-f', 'null', '-'], check=True)"
# The existing ros-base audio_msgs overlay is shared with Agent Core; reuse it.
RUN /bin/bash -c 'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && python3 -c "from audio_msgs.msg import AudioChunk"'
WORKDIR /work
COPY common/ /work/common/
# Only runtime modules. The offline demo and standalone ROS preview live in the test image.
COPY kuavo_teleop/__init__.py kuavo_teleop/live.py kuavo_teleop/model.py kuavo_teleop/session.py kuavo_teleop/teach.py kuavo_teleop/teaching.py kuavo_teleop/transport.py /work/kuavo_teleop/
COPY arm_teach.py arm_teach_schema.py arm_teach_store.py arm_teach_plan.py arm_teach_live.py arm_teach_gravity.py /work/
COPY main.py device.py base_servo.py base_limits.py rosbridge_client.py kuavo_sensors.py peripherals.py camera_specs.py vision_capture.py spatial_telemetry.py speaker.py microphone.py startup.py bootstrap.py connection_defaults.py controlled_spatial.py spatial_client.py map_storage.py spatial_map.py config.yaml driver.yaml /work/
COPY host/ /work/host/
COPY resource/ /work/resource/
COPY deploy/ /deploy/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=42
EXPOSE 15749
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && exec python3 /work/main.py"]
