ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG PYPI_MIRROR=https://pypi.org/simple/
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR
ARG DEBIAN_FRONTEND=noninteractive

WORKDIR /work

# ros-base configures mirrors.tencentyun.com (internal Tencent Cloud VPC).
# Fall back to the public Tencent Cloud mirror when building outside VPC.
RUN (apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated \
         python3-pip python3-colcon-common-extensions cmake build-essential \
         alsa-utils v4l-utils ffmpeg libglib2.0-0) || \
    (sed -i 's|mirrors\.tencentyun\.com|mirrors.cloud.tencent.com|g' /etc/apt/sources.list /etc/apt/sources.list.d/*.list 2>/dev/null || true; \
     apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated \
         python3-pip python3-colcon-common-extensions cmake build-essential \
         alsa-utils v4l-utils ffmpeg libglib2.0-0) && \
    rm -rf /var/lib/apt/lists/*

COPY requirements.txt /work/requirements.txt
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /work/requirements.txt

# Build X-humanoid Omni ROS2 interface packages (xhumanoid_msgs, hric_msgs, bodyctrl_msgs)
COPY msgs/ /omni_ws/src/
RUN cd /omni_ws && \
    . /opt/ros/humble/setup.sh && \
    colcon build --packages-select xhumanoid_msgs hric_msgs bodyctrl_msgs \
        --cmake-args -DBUILD_TESTING=OFF && \
    rm -rf /omni_ws/build /omni_ws/log

# Build-time type-support verification
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /omni_ws/install/setup.bash && \
    python3 -c "from xhumanoid_msgs.msg import BodyStatus, PowerStatus, PowerCtrl; \
    from hric_msgs.msg import MotionStatus; from hric_msgs.srv import SetMotionMode; \
    from bodyctrl_msgs.msg import SbusData, NodeState; \
    from rclpy.type_support import check_for_type_support; \
    [check_for_type_support(t) for t in (BodyStatus, PowerStatus, PowerCtrl, MotionStatus, SetMotionMode, SbusData, NodeState)]"'

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DISTRO=humble \
    PYTHONPATH=/work:/omni_ws/install/xhumanoid_msgs/local/lib/python3.10/dist-packages:/omni_ws/install/hric_msgs/local/lib/python3.10/dist-packages:/omni_ws/install/bodyctrl_msgs/local/lib/python3.10/dist-packages:/ros_ws/install/audio_msgs/local/lib/python3.10/dist-packages:/opt/ros/humble/local/lib/python3.10/dist-packages \
    AMENT_PREFIX_PATH=/omni_ws/install/xhumanoid_msgs:/omni_ws/install/hric_msgs:/omni_ws/install/bodyctrl_msgs:/ros_ws/install/audio_msgs:/ros_ws/install:/opt/ros/humble \
    LD_LIBRARY_PATH=/omni_ws/install/xhumanoid_msgs/lib:/omni_ws/install/hric_msgs/lib:/omni_ws/install/bodyctrl_msgs/lib:/ros_ws/install/audio_msgs/lib:/ros_ws/install/lib:/opt/ros/humble/lib

COPY resource/ /work/resource/
COPY common/ /work/common/
COPY main.py domain_bridge.py joints_spec.py omni_state.py loco.py loco_servo.py light.py audio_devices.py camera.py ext_devices.py config.yaml driver.yaml /work/
COPY deploy/ /deploy/

EXPOSE 15752

CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /omni_ws/install/setup.bash && python3 /work/main.py"]
