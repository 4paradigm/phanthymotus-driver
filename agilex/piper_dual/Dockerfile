# The ARM64 ROS base provides pip, libusb and the ROS message packages.
FROM bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
ARG PYPI_MIRROR=https://pypi.org/simple/
WORKDIR /work
COPY piper/requirements.txt /work/agilex/piper/requirements.txt
RUN pip3 install --no-cache-dir --only-binary=pyrealsense2 -i ${PYPI_MIRROR} -r /work/agilex/piper/requirements.txt
COPY common/ /work/common/
COPY piper/*.py /work/agilex/piper/
COPY piper/resource/ /work/agilex/piper/resource/
COPY main.py hardware.py config.yaml driver.yaml /work/agilex/piper_dual/
COPY world/ /work/agilex/piper_dual/world/
COPY deploy/ /deploy/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PIPER_MOTION_ENABLED=0 PIPER_CAMERA_ENABLED=0
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m agilex.piper_dual.main"]
