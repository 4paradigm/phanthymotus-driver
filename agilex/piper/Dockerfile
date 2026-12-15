# Reuse the project's verified ARM64 ROS/Python dependencies by immutable digest.
# build-local.sh selects the pinned official multiarch base for amd64 builds.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
ARG PIPER_SDK_URL=https://github.com/agilexrobotics/piper_sdk/archive/8d4dc29bd6e753066dedee235c008e90ecb2ab4a.zip
ARG PIPER_SDK_SHA256=89dfa296331abc04b8d7ca5ebbc4dbe21bed44e521e85e8c4716a81e41305c29
# The project base already contains these packages. Only an explicit alternate
# base (for example amd64) needs to install missing packages.
RUN missing=""; \
    for package in python3-pip libusb-1.0-0 ros-humble-rmw-fastrtps-cpp ros-humble-sensor-msgs; do \
        dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -qx 'install ok installed' \
            || missing="$missing $package"; \
    done; \
    if [ -n "$missing" ]; then \
        apt-get update && apt-get install -y --no-install-recommends $missing \
        && rm -rf /var/lib/apt/lists/*; \
    fi
ARG ROS_APT_SOURCE_URL=https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb
ARG ROS_APT_SOURCE_SHA256=110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76
# The pinned project base intentionally carries only a small ROS runtime. Add
# ROS's checksummed apt source and download dependencies without triggering
# libc-bin postinst under ARM64 QEMU. Preserve Jammy's /lib -> usr/lib link
# when a package such as liblzma5 includes a ./lib/ directory.
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${ROS_APT_SOURCE_URL}', '/tmp/ros2-apt-source.deb')" \
    && echo "${ROS_APT_SOURCE_SHA256}  /tmp/ros2-apt-source.deb" | sha256sum -c - \
    && dpkg -i /tmp/ros2-apt-source.deb \
    && rm /tmp/ros2-apt-source.deb \
    && apt-get update \
    && apt-get install -y --download-only --no-install-recommends \
       ros-humble-moveit-msgs=2.2.3-1jammy.20261106.144937 \
       ros-humble-moveit-ros-move-group ros-humble-moveit-planners-ompl ros-humble-moveit-kinematics \
    && bash -eo pipefail -c 'for package in /var/cache/apt/archives/*.deb; do \
           dpkg-deb --fsys-tarfile "$package" | tar --keep-directory-symlink --no-overwrite-dir -xf - -C /; \
       done' \
    && . /opt/ros/humble/setup.sh \
    && python3 -c "from rclpy.action import ActionClient; from rclpy.node import Node; from action_msgs.msg import GoalStatus; from geometry_msgs.msg import PoseStamped; from moveit_msgs.action import MoveGroup; from moveit_msgs.msg import Constraints, JointConstraint, OrientationConstraint, PositionConstraint; from shape_msgs.msg import SolidPrimitive" \
    && deps="$(ldd /opt/ros/humble/lib/moveit_ros_move_group/move_group)" \
    && ! printf '%s\n' "$deps" | grep -F 'not found' \
    && rm -rf /var/cache/apt/archives/*.deb /var/lib/apt/lists/*
WORKDIR /work
COPY requirements.txt /work/agilex/piper/requirements.txt
# COS publication/access dependency and exact pinned artifact: SDK_ARTIFACT.md.
# The SDK URL can be replaced by an approved COS artifact without editing code.
# pip verifies its hash before installation and removes its temporary download;
# --no-cache-dir prevents the ZIP/wheel cache from becoming an image layer.
RUN sed '/^piper-sdk @ /d' /work/agilex/piper/requirements.txt > /tmp/piper-dependencies.txt \
    && pip3 install --no-cache-dir --only-binary=pyrealsense2 -i ${PYPI_MIRROR} -r /tmp/piper-dependencies.txt \
       "${PIPER_SDK_URL}#sha256=${PIPER_SDK_SHA256}" \
    && rm /tmp/piper-dependencies.txt
COPY common/ /work/common/
COPY main.py device.py runtime.py cards.py arm.py arm_control.py control.py mac_can.py camera_capture.py config.yaml driver.yaml /work/agilex/piper/
COPY monitor.py monitor_bundle.py /work/agilex/piper/
COPY status_card.py direct_control.py /work/agilex/piper/
COPY intent_control.py intent_motion.py intent_monitor.py intent_teaching.py /work/agilex/piper/
COPY unified_control.py user_motion.py path_capability.py preset.py /work/agilex/piper/
COPY completion.py /work/agilex/piper/
COPY camera_live.py camera_worker.py camera_owner.py camera_depth.py /work/agilex/piper/
COPY motion_planner.py /work/agilex/piper/
COPY moveit_bundled.py /work/agilex/piper/
COPY three_view_card.py /work/agilex/piper/
COPY resource/ /work/agilex/piper/resource/
COPY deploy/ /deploy/
ARG PIPER_MODEL_REV=ac41fcbcdda598f01b51cf6175ed9a24d0dacadc
ARG PIPER_SRDF_REV=017ffefa64511bc6325bd77ddc4e16065c152051
# Match the vendored URDF to its upstream CAD meshes and the official arm SRDF.
RUN mkdir -p /work/agilex/piper/resource/moveit \
    && python3 -c "from urllib.request import urlretrieve; urlretrieve('https://codeload.github.com/agilexrobotics/piper_ros/tar.gz/${PIPER_MODEL_REV}', '/tmp/piper-model.tar.gz'); urlretrieve('https://raw.githubusercontent.com/agilexrobotics/piper_ros/${PIPER_SRDF_REV}/src/piper_moveit/piper_with_gripper_moveit/config/piper.srdf', '/work/agilex/piper/resource/moveit/piper.srdf')" \
    && echo 'a26f19acbc18468063c0835336e579e6bbf4e2458164040d46beb8a61e151e00  /tmp/piper-model.tar.gz' | sha256sum -c - \
    && echo '957776fb5bf060de0a3924a3abbf83be6e3c7662689c5ac54f8e1d8a8005f371  /work/agilex/piper/resource/moveit/piper.srdf' | sha256sum -c - \
    && tar -xzf /tmp/piper-model.tar.gz -C /work/agilex/piper/resource/moveit --strip-components=3 \
       "piper_ros-${PIPER_MODEL_REV}/src/piper_description/meshes" \
    && rm /tmp/piper-model.tar.gz \
    && PYTHONPATH=/work python3 -c "from agilex.piper.moveit_bundled import move_group_parameters; move_group_parameters('/piper_ci')"
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PIPER_MOTION_ENABLED=0 PIPER_CAMERA_ENABLED=0
EXPOSE 15741
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/agilex/piper/main.py"]
