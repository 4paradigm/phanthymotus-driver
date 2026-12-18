ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
WORKDIR /work
COPY requirements.txt ./
RUN pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r requirements.txt
COPY common/ ./common/
COPY main.py device.py config.yaml ./
COPY deploy/ /deploy/
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0
ENV PYTHONPATH=/work
EXPOSE 15752
CMD ["python3", "/work/main.py"]
