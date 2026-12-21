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
# The pinned SDK above defines none of these names, so the copy adds and never overwrites.
COPY recording_interfaces/msg/*.msg src/aimdk_msgs/msg/
COPY recording_interfaces/srv/*.srv src/aimdk_msgs/srv/
COPY tts_interfaces/msg/*.msg src/aimdk_msgs/msg/
COPY tts_interfaces/srv/*.srv src/aimdk_msgs/srv/
RUN . /opt/ros/humble/setup.sh && MAKEFLAGS=-j3 colcon build --packages-select aimdk_msgs --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
RUN if ! command -v ffmpeg >/dev/null || ! dpkg -s gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends ffmpeg gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good && rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /work
COPY deploy/service.yml deploy/camera-relay.yml /deploy/
COPY common/ common/
# The wildcard packages these Q1 modules, including camera_isp.py, camera_rgb.py,
# camera_relay.py, and loco_servo.py, without a second hand-maintained COPY list.
COPY *.py primebot/q1/
COPY config.yaml primebot/q1/
COPY deploy/jetson_main.py /work/primebot/q1/jetson_main.py
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && python3 -c "from aimdk_msgs.srv import PlayTts, GetVolume, SetVolume, StopTtsTraceId; from aimdk_msgs.msg import TtsStatus; from rclpy.type_support import check_for_type_support; [check_for_type_support(t) for t in (PlayTts, GetVolume, SetVolume, StopTtsTraceId, TtsStatus)]"'
# Keep inherited ROS/CUDA paths and expose each installed overlay even when the
# review runner invokes Python directly with its own PYTHONPATH.
ENV AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:/ros_ws/install/audio_msgs:/ros_ws/install:/opt/ros/humble:$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/q1_ws/install/aimdk_msgs/lib:/ros_ws/install/audio_msgs/lib:/ros_ws/install/lib:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DISTRO=humble
RUN for site in /usr/local/lib/python3.10/dist-packages /usr/lib/python3/dist-packages; do \
      mkdir -p "$site" && \
      printf '%s\n' \
        /work \
        /q1_ws/install/aimdk_msgs/local/lib/python3.10/dist-packages \
        /q1_ws/install/aimdk_msgs/lib/python3.10/site-packages \
        /ros_ws/install/audio_msgs/local/lib/python3.10/dist-packages \
        /ros_ws/install/audio_msgs/lib/python3.10/site-packages \
        /ros_ws/install/local/lib/python3.10/dist-packages \
        /ros_ws/install/lib/python3.10/site-packages \
        /opt/ros/humble/local/lib/python3.10/dist-packages \
        /opt/ros/humble/lib/python3.10/site-packages \
        > "$site/q1_ros_overlays.pth"; \
    done
RUN cat > /usr/local/lib/python3.10/dist-packages/sitecustomize.py <<'PY'
import os
import sys

_OVERLAY_PYTHON = (
    "/work",
    "/q1_ws/install/aimdk_msgs/local/lib/python3.10/dist-packages",
    "/q1_ws/install/aimdk_msgs/lib/python3.10/site-packages",
    "/ros_ws/install/audio_msgs/local/lib/python3.10/dist-packages",
    "/ros_ws/install/audio_msgs/lib/python3.10/site-packages",
    "/ros_ws/install/local/lib/python3.10/dist-packages",
    "/ros_ws/install/lib/python3.10/site-packages",
    "/opt/ros/humble/local/lib/python3.10/dist-packages",
    "/opt/ros/humble/lib/python3.10/site-packages",
)
_OVERLAY_PREFIXES = ("/q1_ws/install/aimdk_msgs", "/ros_ws/install/audio_msgs", "/q1_ws/install", "/ros_ws/install", "/opt/ros/humble")
_OVERLAY_LIBS = ("/q1_ws/install/aimdk_msgs/lib", "/ros_ws/install/audio_msgs/lib", "/ros_ws/install/lib", "/opt/ros/humble/lib")

def _prepend_env(name, values):
    current = [item for item in os.environ.get(name, "").split(os.pathsep) if item]
    merged = list(values)
    merged.extend(item for item in current if item not in merged)
    os.environ[name] = os.pathsep.join(merged)

_prepend_env("AMENT_PREFIX_PATH", _OVERLAY_PREFIXES)
_prepend_env("PYTHONPATH", _OVERLAY_PYTHON)
_prepend_env("LD_LIBRARY_PATH", _OVERLAY_LIBS)
for _path in _OVERLAY_PYTHON:
    if _path not in sys.path:
        sys.path.insert(0, _path)
PY
RUN cp /usr/local/lib/python3.10/dist-packages/sitecustomize.py \
      /usr/lib/python3/dist-packages/sitecustomize.py
RUN PYTHONPATH=/work /usr/bin/python3 - <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from aimdk_msgs.msg import Bms
from rclpy.type_support import check_for_type_support

check_for_type_support(Bms)
if Path("/ros_ws/install/audio_msgs").is_dir():
    from audio_msgs.msg import AudioChunk
    check_for_type_support(AudioChunk)
profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
if not profile.is_file():
    raise FileNotFoundError(profile)
PY
ENV HOME=/tmp ROS_LOG_DIR=/tmp/q1-ros-log
RUN command -v parec >/dev/null && /bin/bash -ec \
    'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"'
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null && gst-inspect-1.0 videoscale >/dev/null \
    && /usr/bin/python3 -c "from primebot.q1 import camera_rgb, camera_relay"
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
