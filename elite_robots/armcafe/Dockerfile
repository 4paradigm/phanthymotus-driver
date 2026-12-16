# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

FROM ${ROS_BASE_IMAGE}

ARG PYPI_MIRROR=https://pypi.org/simple/

WORKDIR /work
COPY requirements.txt /work/elite_robots/armcafe/requirements.txt
# Reuse distro PyYAML from ros-base when importable to avoid redundant pip layers.
RUN set -eu; \
    if ! python3 -c 'import yaml' 2>/dev/null; then \
        python3 -m pip install --no-cache-dir -i "${PYPI_MIRROR}" -r /work/elite_robots/armcafe/requirements.txt; \
    fi; \
    python3 -c 'import yaml'

COPY common/ /work/common/
COPY __init__.py main.py completion.py coffee_client.py coffee_plugin.py config.yaml driver.yaml /work/elite_robots/armcafe/
COPY deploy/ /deploy/

ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/elite_robots/armcafe/main.py"]
