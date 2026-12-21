ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG PYPI_MIRROR=https://pypi.org/simple/
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR

WORKDIR /work

RUN apt-get -o Acquire::AllowInsecureRepositories=true update && \
    apt-get install -y --no-install-recommends --allow-unauthenticated \
        python3-pip \
        python3-colcon-common-extensions \
        cmake \
        build-essential \
        curl \
        git \
        libusb-1.0-0 && \
    rm -rf /var/lib/apt/lists/*

# GStreamer runtime (for Go2 front camera H264 UDP multicast)
RUN apt-get -o Acquire::AllowInsecureRepositories=true update && \
    apt-get install -y --no-install-recommends --allow-unauthenticated \
        gstreamer1.0-tools \
        gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good \
        gstreamer1.0-libav || true && \
    ldconfig && \
    rm -rf /var/lib/apt/lists/*

# FFmpeg CLI + ffprobe: required by the vision_capture card to encode H.264
# MP4s and validate the completed files on-device (the base image ships
# neither). This is the only consumer; the package and its libav* dependency
# chain do grow this Go2-only image.
RUN apt-get -o Acquire::AllowInsecureRepositories=true update && \
    apt-get install -y --no-install-recommends --allow-unauthenticated \
        libasound2-dev \
        libportaudio2 \
        ffmpeg \
        v4l-utils && \
    rm -rf /var/lib/apt/lists/*

# Official SDK supplies calibrated depth units and shares the stereo streams.
# This version provides Linux ARM64 wheels for the image's CPython 3.10.
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} --only-binary=pyrealsense2 \
    pyyaml netifaces numpy opencv-python-headless pyalsaaudio sounddevice pyrealsense2==2.56.5.9235

# Build CycloneDDS 0.10.5 from source
ARG CYCLONEDDS_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/cyclonedds-0.10.5.tar.gz
RUN curl -fsSL ${CYCLONEDDS_URL} \
    | tar xz -C /tmp && \
    mkdir -p /tmp/cyclonedds-0.10.5/build && \
    cd /tmp/cyclonedds-0.10.5/build && \
    cmake .. -DCMAKE_INSTALL_PREFIX=/opt/cyclonedds && \
    cmake --build . --config RelWithDebInfo --parallel --target install && \
    rm -rf /tmp/cyclonedds-0.10.5

ENV CYCLONEDDS_HOME=/opt/cyclonedds
ENV LD_LIBRARY_PATH=/opt/cyclonedds/lib:${LD_LIBRARY_PATH}

RUN pip3 install --no-cache-dir --no-binary cyclonedds -i ${PYPI_MIRROR} cyclonedds==0.10.5

# Isolate rclpy topics (domain 42) from unitree_sdk2py's domain 0.
# Force FastDDS to match agent-core (which has no CycloneDDS rmw installed).
ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV FASTDDS_BUILTIN_TRANSPORTS=DEFAULT

COPY unitree_sdk2py/ /work/unitree_sdk2py/
COPY resource/ /work/resource/
COPY common/ /work/common/
COPY main.py   /work/main.py
COPY device.py /work/device.py
COPY loco_servo.py /work/loco_servo.py
COPY rpc_proxy.py /work/rpc_proxy.py
COPY controlled_spatial.py /work/controlled_spatial.py
COPY spatial.py /work/spatial.py
COPY scan_context.py /work/scan_context.py
COPY path_planner.py /work/path_planner.py
COPY icp.py /work/icp.py
COPY global_registration.py /work/global_registration.py
COPY ext_devices.py /work/ext_devices.py
COPY vision_capture.py /work/vision_capture.py
COPY realsense.py /work/realsense.py
COPY body_mount.py /work/body_mount.py
COPY camera_specs.py /work/camera_specs.py
COPY lidar.py /work/lidar.py
COPY pointcloud_utils.py /work/pointcloud_utils.py
COPY config.yaml /work/config.yaml
COPY deploy/     /deploy/

ENV PYTHONPATH=/work
ENV PYTHONUNBUFFERED=1
# ANSI colour codes are control bytes; in a non-tty container log they are
# exactly the "garbage characters" that make `docker logs` unreadable.
ENV RCUTILS_COLORIZED_OUTPUT=0

# Suppress CycloneDDS tracing to stdout (prevent oversized log messages)
ENV CYCLONEDDS_URI='<CycloneDDS><Domain><Tracing><Verbosity>severe</Verbosity><OutputFile>/dev/null</OutputFile></Tracing></Domain></CycloneDDS>'

EXPOSE 15703

CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && python3 /work/main.py ${NETWORK_INTERFACE:-eth0}"]
