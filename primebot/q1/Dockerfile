ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
RUN if ! command -v colcon >/dev/null || ! dpkg -s curl pulseaudio-utils python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends curl pulseaudio-utils python3-colcon-common-extensions python3-yaml ros-humble-rosidl-default-generators ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /q1_ws
ARG Q1_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/q1-sdk-v1.1.8.0.zip
RUN curl -fsSL --retry 2 --connect-timeout 10 --max-time 300 "$Q1_SDK_URL" -o /tmp/q1-sdk.zip && \
    echo "29d14627da375b30da308fc82c9fdd454e9393ab6b97ca8b51aa6229afffcae8  /tmp/q1-sdk.zip" | sha256sum -c - && \
    python3 -m zipfile -e /tmp/q1-sdk.zip /tmp/q1-sdk && mkdir -p src && \
    mv /tmp/q1-sdk/q1-sdk-v1.1.8.0/aimdk_msgs src/ && rm -rf /tmp/q1-sdk /tmp/q1-sdk.zip
COPY motion_msgs/*.msg src/aimdk_msgs/msg/
COPY tts_interfaces/msg/*.msg src/aimdk_msgs/msg/
COPY tts_interfaces/srv/*.srv src/aimdk_msgs/srv/
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
RUN if ! command -v ffmpeg >/dev/null || ! dpkg -s gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends ffmpeg gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /work
# Keep the inference stack (including its own numpy/protobuf) out of ROS Python.
RUN set -eu; \
    apt-get update && apt-get install -y --no-install-recommends python3-venv libportaudio2 && \
    rm -rf /var/lib/apt/lists/*; \
    /usr/bin/python3 -m venv /opt/q1-av
# Scope mirror changes to pip so they cannot invalidate the ARM64 apt/SDK layers.
ARG PYPI_MIRROR=https://pypi.org/simple/
RUN set -eu; \
    pip_install() { \
      for attempt in 1 2 3; do \
        if /opt/q1-av/bin/pip install --only-binary=:all: --no-cache-dir \
          --disable-pip-version-check --progress-bar off \
          --index-url "${PYPI_MIRROR:-https://pypi.org/simple/}" \
          --timeout 60 --retries 5 "$@"; then \
          return 0; \
        fi; \
        echo "pip install failed (attempt ${attempt}/3), retrying in 5s..." >&2; \
        sleep 5; \
      done; \
      return 1; \
    }; \
    pip_install \
      numpy==1.26.4 opencv-python-headless==4.10.0.84 protobuf==4.25.8 \
      webrtcvad-wheels==2.0.14.post1 matplotlib==3.9.4 absl-py attrs flatbuffers sounddevice sentencepiece; \
    pip_install --no-deps mediapipe==0.10.18; \
    /opt/q1-av/bin/python -c 'import webrtcvad,mediapipe as mp; mp.solutions.face_mesh.FaceMesh(max_num_faces=5).close()'
COPY speaker_facing.py speaker_sensors.py speaker_fusion.py primebot/q1/
COPY deploy/service.yml deploy/camera-relay.yml /deploy/
COPY common/ common/
COPY camera_rgb.py camera_isp.py camera_relay.py primebot/q1/
COPY main.py battery.py led.py led_robot.py loco_state.py loco.py motion.py relative_motion.py acp.py \
     vendor_link.py sdk_network.py imu.py imu_source.py preset_postures.py preset_robot.py mic.py tts.py \
     joints.py joints_reader.py skeleton_model.py expression.py vision_capture.py config.yaml primebot/q1/
COPY deploy/jetson_main.py /work/primebot/q1/jetson_main.py
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && python3 -c "from aimdk_msgs.srv import PlayTts, GetVolume, SetVolume, StopTtsTraceId; from aimdk_msgs.msg import TtsStatus; from rclpy.type_support import check_for_type_support; [check_for_type_support(t) for t in (PlayTts, GetVolume, SetVolume, StopTtsTraceId, TtsStatus)]"'
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV HOME=/tmp ROS_LOG_DIR=/tmp/q1-ros-log
RUN command -v parec >/dev/null && /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"'
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null && gst-inspect-1.0 videoscale >/dev/null \
    && /usr/bin/python3 -c "from primebot.q1 import camera_rgb, camera_relay"
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
