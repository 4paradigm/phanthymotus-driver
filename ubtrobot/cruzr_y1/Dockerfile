ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}

WORKDIR /work
COPY common/ /work/common/
COPY main.py device.py cards.py telemetry.py external_ros.py reader_process.py smoke_external.py config.yaml driver.yaml requirements.txt /work/

RUN python3 -m pip install --no-cache-dir -r /work/requirements.txt

ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/dds-local.xml
ENV PYTHONPATH=/work
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0

COPY dds-local.xml /opt/phanthy-motus/dds-local.xml
COPY deploy/ /deploy/
COPY common/logsafe.py /deploy/worker/common/logsafe.py

EXPOSE 15751
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/main.py"]
