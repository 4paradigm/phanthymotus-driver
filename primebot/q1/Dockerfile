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
# The vendor message sources live in the official public SDK repository. Pin an
# immutable commit instead of shipping or re-hosting a binary SDK archive.
ARG Q1_SDK_REF=618d995d4362f981ab5945624f8be9343c2cb68b
ARG Q1_SDK_URL=https://github.com/QyroTech/qyro-q1-sdk/archive/${Q1_SDK_REF}.tar.gz
RUN curl -fsSL --retry 2 --connect-timeout 10 --max-time 600 "$Q1_SDK_URL" -o /tmp/q1-sdk.tar.gz && \
    mkdir -p /tmp/q1-sdk && \
    tar -xzf /tmp/q1-sdk.tar.gz -C /tmp/q1-sdk --strip-components=1 && \
    echo "c857262ba7628577db3de7490837d790531dd6b10420ce2ad58458d551d4a66e  /tmp/q1-sdk/aimdk_msgs/interaction/srv/PlayEmotion.srv" | sha256sum -c - && \
    echo "91e66ba438a162d08e94db94fcca018c78086bcc40642d2b9cd5edd3024ad4bc  /tmp/q1-sdk/aimdk_msgs/hal/msg/JointStateArray.msg" | sha256sum -c - && \
    mkdir -p src && mv /tmp/q1-sdk/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.tar.gz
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
