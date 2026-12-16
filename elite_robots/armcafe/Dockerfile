# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

FROM ${ROS_BASE_IMAGE}

WORKDIR /work
COPY common/ /work/common/
COPY __init__.py main.py coffee_client.py coffee_schemas.py coffee_ops.py coffee_plugin.py config.yaml driver.yaml /work/elite_robots/armcafe/
COPY deploy/ /deploy/

ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/elite_robots/armcafe/main.py"]
