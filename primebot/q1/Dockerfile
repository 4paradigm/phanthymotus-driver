ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

# The vendor message workspace is compiled once here; the runtime stage only
# installs the packages needed to load those messages.
FROM ${ROS_BASE_IMAGE} AS sdk_builder
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl python3-colcon-common-extensions python3-yaml \
      ros-humble-rosidl-default-generators ros-humble-nav-msgs \
      ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /q1_ws
ARG Q1_SDK_URL=https://github.com/PengYu0205/phanthymotus-driver/releases/download/q1-sdk-v1.1.8.0/q1-sdk.zip
RUN curl -fsSL --retry 2 --connect-timeout 10 --max-time 600 "$Q1_SDK_URL" -o /tmp/q1-sdk.zip && \
    echo "29d14627da375b30da308fc82c9fdd454e9393ab6b97ca8b51aa6229afffcae8  /tmp/q1-sdk.zip" | sha256sum -c - && \
    python3 -m zipfile -e /tmp/q1-sdk.zip /tmp/q1-sdk && mkdir -p src && \
    mv /tmp/q1-sdk/q1-sdk-v1.1.8.0/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.zip
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && \
    rm -rf src build log

FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-yaml ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /work
COPY --from=sdk_builder /q1_ws/install /q1_ws/install
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py battery.py robot.py expression.py config.yaml primebot/q1/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
