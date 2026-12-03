ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg python3-yaml \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py vision_capture.py config.yaml primebot/q1-vision-capture/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15848
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 /work/primebot/q1-vision-capture/main.py"]
