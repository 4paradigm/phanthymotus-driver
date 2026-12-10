# Pinned for reproducible builds. This is the digest that ros-base:latest
# resolved to when this branch was prepared; it is the same base revision and
# therefore adds no image size by itself. Move the pin deliberately when the
# fleet base changes.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
ARG ICEORYX_VERSION=v2.95.4

# Build the vendor message workspace, the pinned iceoryx runtime and the
# read-only subscriber. Only generated installs and runtime libraries are kept.
FROM ${ROS_BASE_IMAGE} AS builder
ARG DEBIAN_FRONTEND=noninteractive
ARG ICEORYX_VERSION
ARG ICEORYX_COMMIT=c616c3bd0f4147af6d5b33e89f66136da50d7902
ARG ICEORYX_SHA256=9ad711fd38aae47dd49ee5c0c18266bb8ba2fc4170e493f50fbf128f8788ff3a
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl libacl1-dev build-essential cmake \
      python3-colcon-common-extensions python3-yaml \
      ros-humble-rosidl-default-generators ros-humble-nav-msgs \
      ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && \
    rm -rf /var/lib/apt/lists/*
# No COS mirror exists yet; the URL is overridable so deployments can switch
# to a COS copy without editing this file. The archive stays SHA-256 pinned.
ARG ICEORYX_URL="https://codeload.github.com/eclipse-iceoryx/iceoryx/tar.gz/${ICEORYX_COMMIT}"
RUN curl -fsSL --retry 5 --retry-all-errors --retry-delay 3 \
      --connect-timeout 10 --max-time 600 "$ICEORYX_URL" -o /tmp/iceoryx.tar.gz && \
    echo "${ICEORYX_SHA256}  /tmp/iceoryx.tar.gz" | sha256sum -c - && \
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
# Prune here, in the builder: a rm after the runtime COPY would only add a
# whiteout layer and ship the deleted bytes anyway. Keep the shared libraries
# the reader resolves; drop cmake packaging and the RouDi/gateway/introspection
# variants a client container cannot use.
RUN rm -rf /opt/iceoryx/lib/cmake && \
    rm -f /opt/iceoryx/lib/libiceoryx_introspection* \
          /opt/iceoryx/lib/libiceoryx_posh_config* \
          /opt/iceoryx/lib/libiceoryx_posh_gateway* \
          /opt/iceoryx/lib/libiceoryx_posh_roudi*
WORKDIR /q1_ws
ARG Q1_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/q1-sdk-v1.1.8.0.zip
RUN curl -fsSL --retry 5 --retry-all-errors --retry-delay 3 \
      --connect-timeout 10 --max-time 600 "$Q1_SDK_URL" -o /tmp/q1-sdk.zip && \
    echo "29d14627da375b30da308fc82c9fdd454e9393ab6b97ca8b51aa6229afffcae8  /tmp/q1-sdk.zip" | sha256sum -c - && \
    python3 -m zipfile -e /tmp/q1-sdk.zip /tmp/q1-sdk && mkdir -p src && \
    mv /tmp/q1-sdk/q1-sdk-v1.1.8.0/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.zip
COPY motion_msgs/*.msg src/aimdk_msgs/msg/
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && rm -rf src build log

FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      pulseaudio-utils python3-yaml ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && \
    rm -rf /var/lib/apt/lists/*
# iceoryx resolves the numeric uid; service.yml runs as 1000:1000.
RUN groupadd -g 1000 run && useradd -u 1000 -g 1000 -M -s /usr/sbin/nologin run
WORKDIR /work
COPY --from=builder /opt/iceoryx/lib /opt/iceoryx/lib
COPY --from=builder /iox_reader /work/primebot/q1/iox_reader
COPY --from=builder /q1_ws/install /q1_ws/install
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py battery.py vendor_link.py sdk_network.py preset_postures.py preset_robot.py mic.py \
     joints.py joints_dual.py skeleton_model.py expression.py config.yaml primebot/q1/
COPY deploy/jetson_main.py /work/primebot/q1/jetson_main.py
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV HOME=/tmp ROS_LOG_DIR=/tmp/q1-ros-log
RUN command -v parec >/dev/null && /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"'
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
