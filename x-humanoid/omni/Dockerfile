ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

# ── Stage 1: Build X-humanoid Omni ROS 2 interface packages ──────────────────
# Keeps build-essential, cmake, colcon and msg sources out of the runtime image.
FROM ${ROS_BASE_IMAGE} AS builder
ARG DEBIAN_FRONTEND=noninteractive

RUN (apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated \
         python3-colcon-common-extensions cmake build-essential) || \
    (sed -i 's|mirrors\.tencentyun\.com|mirrors.cloud.tencent.com|g' /etc/apt/sources.list /etc/apt/sources.list.d/*.list 2>/dev/null || true; \
     apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated \
         python3-colcon-common-extensions cmake build-essential) && \
    rm -rf /var/lib/apt/lists/*

COPY msgs/ /omni_ws/src/
RUN cd /omni_ws && \
    . /opt/ros/humble/setup.sh && \
    colcon build --packages-select xhumanoid_msgs hric_msgs bodyctrl_msgs \
        --cmake-args -DBUILD_TESTING=OFF && \
    rm -rf /omni_ws/build /omni_ws/log /omni_ws/src

# Build-time type-support verification
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /omni_ws/install/setup.bash && \
    python3 -c "from xhumanoid_msgs.msg import BodyStatus, PowerStatus, PowerCtrl; \
    from hric_msgs.msg import MotionStatus; from hric_msgs.srv import SetMotionMode; \
    from bodyctrl_msgs.msg import SbusData, NodeState; \
    from rclpy.type_support import check_for_type_support; \
    [check_for_type_support(t) for t in (BodyStatus, PowerStatus, PowerCtrl, MotionStatus, SetMotionMode, SbusData, NodeState)]"'

# ── Stage 2: Minimal runtime image ───────────────────────────────────────────
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG INSTALL_CAMERA_DEPS=0
ARG DEBIAN_FRONTEND=noninteractive

WORKDIR /work

# Runtime-only OS utilities:
# - Default build installs ONLY `dbus` (host_services.py talks to host systemd),
#   avoiding OpenCV/glib bloat and leaving ros-base's apt numpy 1.21.5 untouched.
# - Pass `--build-arg INSTALL_CAMERA_DEPS=1` when building for D455-equipped units
#   that enable optional `plugins.camera.enabled: true` (adds libglib2.0-0 + OpenCV).
RUN PKGS="dbus"; \
    if [ "${INSTALL_CAMERA_DEPS}" = "1" ]; then PKGS="${PKGS} libglib2.0-0"; fi; \
    (apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated ${PKGS}) || \
    (sed -i 's|mirrors\.tencentyun\.com|mirrors.cloud.tencent.com|g' /etc/apt/sources.list /etc/apt/sources.list.d/*.list 2>/dev/null || true; \
     apt-get -o Acquire::AllowInsecureRepositories=true update && \
     apt-get install -y --no-install-recommends --allow-unauthenticated ${PKGS}) && \
    rm -rf /var/lib/apt/lists/*

# Optional camera deps: opencv-python-headless<4.11 requires numpy>=1.21.2, already
# satisfied by ros-base's apt numpy 1.21.5; `--no-deps` prevents pip from installing
# a newer numpy wheel that would shadow ros-base's numpy for Humble C extensions.
COPY requirements.txt /work/requirements.txt
RUN if [ "${INSTALL_CAMERA_DEPS}" = "1" ]; then \
        pip3 install --no-cache-dir --no-deps -i ${PYPI_MIRROR} -r /work/requirements.txt; \
    fi

COPY --from=builder /omni_ws/install /omni_ws/install

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DISTRO=humble \
    PYTHONPATH=/work

COPY resource/ /work/resource/
COPY common/ /work/common/
COPY *.py config.yaml driver.yaml /work/
COPY deploy/ /deploy/

# Loopback-only MCP endpoint (main.py binds 127.0.0.1:15753 under network_mode: host)
EXPOSE 15753

# /ros_ws/install provides audio_msgs from ros-base (deploy/ros-base/Dockerfile);
# /omni_ws/install provides Omni vendor messages compiled in the builder stage.
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && [ -f /ros_ws/install/setup.bash ] && source /ros_ws/install/setup.bash || true; source /omni_ws/install/setup.bash && python3 /work/main.py"]
