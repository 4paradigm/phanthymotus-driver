ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
WORKDIR /work
COPY requirements.txt ./
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r requirements.txt
COPY common/__init__.py common/logsafe.py common/teleop_contract.py common/vendor_runtime.py /work/common/
COPY evdev_reader.py ros2.py device.py main.py config.yaml driver.yaml ./
COPY dds-local.xml /opt/phanthy-motus/dds-local.xml
COPY deploy/ /deploy/
ENV RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1 PYTHONPATH=/work ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/dds-local.xml ROS_LOCALHOST_ONLY=0
RUN PYTHONDONTWRITEBYTECODE=1 python3 -c "import common.logsafe, common.teleop_contract, common.vendor_runtime, evdev_reader, ros2, device, main"
EXPOSE 15752
CMD ["/bin/bash", "-lc", "source /opt/ros/humble/setup.bash && exec python3 /work/main.py"]
