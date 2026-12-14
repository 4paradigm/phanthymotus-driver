ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN set -eu; missing=""; \
    for package in python3-yaml ros-humble-rclpy ros-humble-std-msgs ros-humble-rmw-fastrtps-cpp; do \
      if ! dpkg -s "$package" >/dev/null 2>&1; then missing="$missing $package"; fi; \
    done; \
    if [ -n "$missing" ]; then \
      apt-get update; apt-get install -y --no-install-recommends $missing; \
      rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /work
COPY common/ common/
COPY main.py loco_servo.py config.yaml primebot/q1_loco_servo/
COPY deploy/service.yml /deploy/service.yml
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=42 HOME=/tmp ROS_LOG_DIR=/tmp/q1-loco-servo-ros-log
EXPOSE 15752
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 /work/primebot/q1_loco_servo/main.py"]
