ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
ARG ICEORYX_VERSION=v2.95.4
# Immutable commit behind tag v2.95.4; archives are verified below.
ARG ICEORYX_COMMIT=c616c3bd0f4147af6d5b33e89f66136da50d7902

# Build the exact iceoryx version used by Q1 plus a read-only subscriber.
# The final image keeps only the runtime libraries and the reader; headers,
# cmake and the source tree stay in this stage.
FROM ${ROS_BASE_IMAGE} AS iox_builder
ARG DEBIAN_FRONTEND=noninteractive
ARG ICEORYX_VERSION
ARG ICEORYX_COMMIT
RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake build-essential curl ca-certificates libacl1-dev && \
    rm -rf /var/lib/apt/lists/*
RUN curl -fsSL --retry 5 --retry-all-errors --retry-delay 3 \
      --connect-timeout 10 --max-time 600 \
      "https://github.com/eclipse-iceoryx/iceoryx/archive/${ICEORYX_COMMIT}.tar.gz" \
      -o /tmp/iceoryx.tar.gz && \
    mkdir -p /tmp/iceoryx && \
    tar -xzf /tmp/iceoryx.tar.gz -C /tmp/iceoryx --strip-components=1 && \
    echo "37f5b319ccf168c442e9057d16d7e09a019b359fbfe36e2786bd8d8d931d66aa  /tmp/iceoryx/VERSION" | sha256sum -c - && \
    echo "e8a77b371040e6690e597ba51d94e0ad97176f1091aa38560f77040f23fdbf35  /tmp/iceoryx/iceoryx_meta/CMakeLists.txt" | sha256sum -c - && \
    cmake -S /tmp/iceoryx/iceoryx_meta -B /tmp/iceoryx/build \
      -DCMAKE_BUILD_TYPE=Release -DBUILD_TEST=OFF -DBUILD_EXAMPLES=OFF \
      -DBUILD_SHARED_LIBS=ON -DCMAKE_INSTALL_PREFIX=/opt/iceoryx && \
    cmake --build /tmp/iceoryx/build --parallel 3 && \
    cmake --install /tmp/iceoryx/build && \
    rm -rf /tmp/iceoryx /tmp/iceoryx.tar.gz
COPY iox_reader.cpp /tmp/iox_reader.cpp
RUN g++ -std=c++17 -O2 \
      -I/opt/iceoryx/include/iceoryx/${ICEORYX_VERSION} \
      /tmp/iox_reader.cpp \
      -L/opt/iceoryx/lib \
      -Wl,-rpath,/opt/iceoryx/lib \
      -Wl,--start-group -liceoryx_binding_c -liceoryx_posh -liceoryx_hoofs -liceoryx_platform -Wl,--end-group \
      -lpthread -lrt -o /iox_reader

FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
# iceoryx resolves the numeric uid of the runtime user; service.yml runs as
# 1000:1000, so that uid must exist in passwd or segmentation fails silently.
RUN groupadd -g 1000 run && useradd -u 1000 -g 1000 -M -s /usr/sbin/nologin run
RUN if ! command -v colcon >/dev/null || ! dpkg -s curl python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends curl python3-colcon-common-extensions python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /q1_ws
# The vendor message sources live in the official public SDK repository. Pin an
# immutable commit instead of shipping or re-hosting a binary SDK archive.
ARG Q1_SDK_REF=618d995d4362f981ab5945624f8be9343c2cb68b
ARG Q1_SDK_URL=https://github.com/QyroTech/qyro-q1-sdk/archive/${Q1_SDK_REF}.tar.gz
RUN curl -fsSL --retry 5 --retry-all-errors --retry-delay 3 \
      --connect-timeout 10 --max-time 600 "$Q1_SDK_URL" -o /tmp/q1-sdk.tar.gz && \
    mkdir -p /tmp/q1-sdk && \
    tar -xzf /tmp/q1-sdk.tar.gz -C /tmp/q1-sdk --strip-components=1 && \
    echo "c857262ba7628577db3de7490837d790531dd6b10420ce2ad58458d551d4a66e  /tmp/q1-sdk/aimdk_msgs/interaction/srv/PlayEmotion.srv" | sha256sum -c - && \
    echo "91e66ba438a162d08e94db94fcca018c78086bcc40642d2b9cd5edd3024ad4bc  /tmp/q1-sdk/aimdk_msgs/hal/msg/JointStateArray.msg" | sha256sum -c - && \
    mkdir -p src && mv /tmp/q1-sdk/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.tar.gz
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py battery.py robot.py joints.py joints_dual.py config.yaml primebot/q1/
# Only iceoryx runtime libraries + reader are kept; see README for the size cost.
COPY --from=iox_builder /opt/iceoryx/lib /opt/iceoryx/lib
COPY --from=iox_builder /iox_reader /work/primebot/q1/iox_reader
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
