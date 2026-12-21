# Build with driver files + common/ in the context (the build.sh convention).
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
WORKDIR /driver
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
COPY requirements.txt /driver/rokae/helios_waist/requirements.txt
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /driver/rokae/helios_waist/requirements.txt
COPY common/ /driver/common/
# Copy the whole package so a newly added module is present at build time
# instead of failing at first call. deploy/ stays separate (mounted at /deploy).
COPY *.py *.yaml /driver/rokae/helios_waist/
COPY deploy/ /deploy/
ENV PYTHONPATH=/driver PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0
CMD ["python3", "-m", "rokae.helios_waist.main"]
