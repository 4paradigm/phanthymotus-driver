ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
# PyYAML (python3-yaml) is preinstalled in ros-base (required by common/vendor_runtime.load_config);
# no pip install needed.
WORKDIR /work
COPY common/ ./common/
COPY main.py device.py schemas.py config.yaml ./
COPY deploy/ /deploy/
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0
ENV PYTHONPATH=/work
EXPOSE 15754
CMD ["python3", "/work/main.py"]
