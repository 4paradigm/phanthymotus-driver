# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG PYPI_MIRROR=https://pypi.org/simple/

FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR

WORKDIR /work
COPY requirements.txt /work/requirements.txt
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /work/requirements.txt
COPY common/ /work/common/
COPY __init__.py main.py coffee_client.py coffee_ops.py coffee_plugin.py coffee_schemas.py config.yaml /work/qarmbot/armcafe/
COPY deploy/ /deploy/

ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0     ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/qarmbot/armcafe/main.py"]
