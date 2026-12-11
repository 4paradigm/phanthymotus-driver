# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}

WORKDIR /work
COPY requirements.txt /work/elite_robots/armcafe/requirements.txt
RUN python3 -m pip install --no-cache-dir -r /work/elite_robots/armcafe/requirements.txt

# 如需在容器内直连艾利特 CS 机械臂，可将预编译的 elite_cs_sdk*.whl 放入 wheels/ 或在扩展构建阶段安装。
COPY common/ /work/common/
COPY __init__.py main.py ownership.py completion.py model.py coffee_client.py coffee_plugin.py arm_client.py arm_plugin.py config.yaml driver.yaml /work/elite_robots/armcafe/
COPY resource/ /work/elite_robots/armcafe/resource/
COPY deploy/ /deploy/

ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0     ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/elite_robots/armcafe/main.py"]
