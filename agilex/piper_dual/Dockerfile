ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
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
WORKDIR /work
COPY piper_shared/requirements.txt /work/agilex/piper_shared/requirements.txt
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /work/agilex/piper_shared/requirements.txt
COPY common/ /work/common/
COPY piper_shared/*.py /work/agilex/piper_shared/
COPY piper_shared/resource/ /work/agilex/piper_shared/resource/
COPY main.py hardware.py config.yaml driver.yaml /work/agilex/piper_dual/
COPY world/ /work/agilex/piper_dual/world/
COPY deploy/ /deploy/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PIPER_MOTION_ENABLED=0 PIPER_CAMERA_ENABLED=0
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m agilex.piper_dual.main"]
