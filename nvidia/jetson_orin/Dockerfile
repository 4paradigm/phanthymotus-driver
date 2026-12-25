ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
ARG PYPI_MIRROR=https://pypi.org/simple/
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR

RUN missing=""; \
    for package in python3-pip libusb-1.0-0 libglib2.0-0 util-linux v4l-utils pulseaudio-utils ros-humble-rmw-fastrtps-cpp ros-humble-sensor-msgs; do \
        dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -qx 'install ok installed' \
            || missing="$missing $package"; \
    done; \
    if [ -n "$missing" ]; then \
        apt-get update && apt-get install -y --no-install-recommends $missing \
        && rm -rf /var/lib/apt/lists/*; \
    fi

WORKDIR /work
COPY requirements.txt /work/nvidia/jetson_orin/requirements.txt
RUN pip3 install --no-cache-dir --only-binary=pyrealsense2 -i ${PYPI_MIRROR} \
    -r /work/nvidia/jetson_orin/requirements.txt

COPY common/ /work/common/
COPY __init__.py main.py device.py ext_camera.py ext_audio.py pulse_audio.py bluetooth_audio.py config.yaml driver.yaml /work/nvidia/jetson_orin/
COPY deploy/ /deploy/

RUN . /opt/ros/humble/setup.sh && \
    . /ros_ws/install/setup.sh && \
    command -v pactl >/dev/null && \
    command -v parec >/dev/null && \
    command -v paplay >/dev/null && \
    command -v v4l2-ctl >/dev/null && \
    PYTHONPATH="/work:${PYTHONPATH:-}" python3 -c "import nvidia.jetson_orin.main, nvidia.jetson_orin.device, nvidia.jetson_orin.ext_camera, nvidia.jetson_orin.ext_audio, nvidia.jetson_orin.pulse_audio, nvidia.jetson_orin.bluetooth_audio; from audio_msgs.msg import AudioChunk; from sensor_msgs.msg import CompressedImage; import dbus_next, cv2, numpy, yaml; print('jetson_orin runtime imports ok')"

ENV PYTHONPATH=/work \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=42 \
    ROS_LOCALHOST_ONLY=0

EXPOSE 15754
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && python3 /work/nvidia/jetson_orin/main.py"]
