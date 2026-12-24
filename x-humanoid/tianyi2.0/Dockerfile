ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG PYPI_MIRROR=https://pypi.org/simple/
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR
ARG TARGETARCH

WORKDIR /work

# The ARM64 RealSense wheel links libusb-1.0.so.0; ros-base does not supply it.
# Tianyi RGB-D mounts use tf2_ros; keep this dependency local.
RUN apt-get -o Acquire::AllowInsecureRepositories=true update && \
    apt-get install -y --no-install-recommends --allow-unauthenticated \
        python3-pip \
        python3-colcon-common-extensions \
        ros-humble-tf2-ros \
        cmake \
        build-essential \
        curl \
        espeak-ng \
        alsa-utils \
        v4l-utils \
        libasound2-dev \
        sshpass \
        openssh-client \
        libusb-1.0-0 && \
    rm -rf /var/lib/apt/lists/*

COPY requirements.txt /work/requirements.txt
# Use the prebuilt RealSense wheel; never compile the native SDK in this image.
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} --only-binary=pyrealsense2 \
    -r /work/requirements.txt

# Build tianyi ROS2 message packages (bodyctrl_msgs + lyre_msgs)
COPY msgs/ /tianyi_ws/src/
RUN cd /tianyi_ws && \
    . /opt/ros/humble/setup.sh && \
    colcon build --packages-select bodyctrl_msgs lyre_msgs || \
    echo "WARNING: msg build failed, will run in stub mode"

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0
ENV OPENBLAS_NUM_THREADS=1
ENV OMP_NUM_THREADS=1
ENV MKL_NUM_THREADS=1
ENV NUMEXPR_NUM_THREADS=1
ENV OPENCV_FOR_THREADS_NUM=1

# Ensure tianyi msg packages are on PYTHONPATH (base image entrypoint won't source them)
ENV PYTHONPATH=/tianyi_ws/install/lyre_msgs/local/lib/python3.10/dist-packages:/tianyi_ws/install/bodyctrl_msgs/local/lib/python3.10/dist-packages:${PYTHONPATH}
ENV AMENT_PREFIX_PATH=/tianyi_ws/install/bodyctrl_msgs:/tianyi_ws/install/lyre_msgs:${AMENT_PREFIX_PATH}
ENV LD_LIBRARY_PATH=/tianyi_ws/install/bodyctrl_msgs/lib:/tianyi_ws/install/lyre_msgs/lib:${LD_LIBRARY_PATH}

# loco_servo needs the official Slamware C++ headers/static libraries because
# Tianyi has no ROS /cmd_vel subscriber. build_sdk.sh pins both SDK packages by
# SHA-256, installs only the stripped private worker plus required notices, and
# deletes the downloaded SDK/source/build tree. This deliberately grows only
# the Tianyi image; other driver targets do not inherit the vendor SDK payload.
COPY native/ /tmp/tianyi-loco-sdk-src/
RUN sh /tmp/tianyi-loco-sdk-src/build_sdk.sh "${TARGETARCH:-$(uname -m)}" && \
    rm -rf /tmp/tianyi-loco-sdk-src

COPY resource/ /work/resource/
COPY common/ /work/common/
COPY main.py device.py head_depth_calibration.py head_body_mount.py head_servo.py head_servo_process.py servo_ipc.py wrist_cameras.py wrist_camera_devices.py servo.py joints_bridge.py light.py nav_client.py loco_state.py loco_odometry.py loco_servo.py loco_servo_process.py slamtec_velocity.py ext_devices.py audio_sender.py config.yaml driver.yaml controlled_spatial.py controlled_spatial_map.py weigh.py socket_bridge.py bridge_integration.py bridged_publisher.py slam_pointcloud.py rgbd_camera.py rgbd_camera_process.py camera_mount.py capture_clock.py /work/
COPY dds-local.xml /opt/phanthy-motus/
COPY deploy/     /deploy/
RUN mkdir -p /opt/phanthy-motus/data/maps

EXPOSE 15707

CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && (source /tianyi_ws/install/setup.bash 2>/dev/null || true) && python3 /work/main.py"]
