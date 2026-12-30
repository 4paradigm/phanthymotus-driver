# Reuse the project's verified ARM64 ROS/Python dependencies by immutable digest.
# build-local.sh selects the pinned official multiarch base for amd64 builds.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
# Independent optional mirrors for missing AMD64 dependencies; keep archive signatures.
ARG PIPER_APT_MIRROR=
ARG PIPER_ROS_APT_MIRROR=
ARG PIPER_SDK_URL=https://github.com/agilexrobotics/piper_sdk/archive/8d4dc29bd6e753066dedee235c008e90ecb2ab4a.zip
ARG PIPER_SDK_SHA256=89dfa296331abc04b8d7ca5ebbc4dbe21bed44e521e85e8c4716a81e41305c29
# The project base already contains these packages. Only an explicit alternate
# base (for example amd64) needs to install missing packages.
RUN set -e; missing=""; \
    for package in python3-pip libusb-1.0-0 ros-humble-rmw-fastrtps-cpp ros-humble-sensor-msgs; do \
        dpkg-query -W -f='${Status}' "$package" 2>/dev/null | grep -qx 'install ok installed' \
            || missing="$missing $package"; \
    done; \
    if [ -n "$missing" ]; then \
        if [ -n "$PIPER_APT_MIRROR" ]; then \
            case "$PIPER_APT_MIRROR" in *[!a-zA-Z0-9.-]*) exit 1;; esac; \
            for file in /etc/apt/sources.list /etc/apt/sources.list.d/ubuntu.sources; do \
                [ -f "$file" ] || continue; \
                sed -E -i --follow-symlinks -e "s|https?://archive.ubuntu.com/ubuntu|https://${PIPER_APT_MIRROR}/ubuntu|g" -e "s|https?://security.ubuntu.com/ubuntu|https://${PIPER_APT_MIRROR}/ubuntu|g" "$file"; \
            done; \
        fi; \
        if [ -n "$PIPER_ROS_APT_MIRROR" ]; then \
            printf '%s\n' "$PIPER_ROS_APT_MIRROR" | grep -Eq '^https://[a-zA-Z0-9.-]+(/[a-zA-Z0-9._/-]+)?$' || exit 1; \
            if [ ! -e /etc/apt/sources.list.d/ros2.list ] && [ ! -e /etc/apt/sources.list.d/ros2.sources ] && [ -f /usr/share/ros-apt-source/ros2.sources ]; then \
                ln -s /usr/share/ros-apt-source/ros2.sources /etc/apt/sources.list.d/ros2.sources; \
            fi; \
            for file in /etc/apt/sources.list.d/ros2.list /etc/apt/sources.list.d/ros2.sources; do \
                [ -f "$file" ] || continue; \
                sed -E -i --follow-symlinks -e "s|https?://packages.ros.org/ros2/ubuntu|${PIPER_ROS_APT_MIRROR%/}|g" \
                    -e 's/^Types: deb deb-src$/Types: deb/' -e '/^deb-src /d' "$file"; \
            done; \
        fi; \
        apt-get -o Acquire::Retries=3 -o Acquire::https::Timeout=30 update && apt-get -o Acquire::Retries=3 -o Acquire::https::Timeout=30 install -y --no-install-recommends $missing \
        && rm -rf /var/lib/apt/lists/*; \
    fi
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
COPY camera_live.py camera_worker.py camera_owner.py camera_depth.py ext_camera.py /work/agilex/piper/
COPY three_view_card.py /work/agilex/piper/
COPY resource/ /work/agilex/piper/resource/
COPY deploy/ /deploy/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PIPER_MOTION_ENABLED=0 PIPER_CAMERA_ENABLED=0
EXPOSE 15741
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/agilex/piper/main.py"]
