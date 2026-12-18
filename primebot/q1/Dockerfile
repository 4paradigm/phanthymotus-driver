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
# The review runner starts Python without sourcing ROS. The vendor worker
# resolves its DDS profile through ament; audio_msgs has its own colcon prefix.
ENV AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:/ros_ws/install/audio_msgs:/ros_ws/install:/opt/ros/humble:$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/q1_ws/install/aimdk_msgs/lib:/ros_ws/install/audio_msgs/lib:/ros_ws/install/lib:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DISTRO=humble
# A .pth file survives PYTHONPATH overrides and leaves Ubuntu's sitecustomize intact.
RUN printf '%s\n' \
      /work \
      /q1_ws/install/aimdk_msgs/local/lib/python3.10/dist-packages \
      /q1_ws/install/aimdk_msgs/lib/python3.10/site-packages \
      /ros_ws/install/audio_msgs/local/lib/python3.10/dist-packages \
      /ros_ws/install/audio_msgs/lib/python3.10/site-packages \
      /ros_ws/install/local/lib/python3.10/dist-packages \
      /ros_ws/install/lib/python3.10/site-packages \
      /opt/ros/humble/local/lib/python3.10/dist-packages \
      /opt/ros/humble/lib/python3.10/site-packages \
      > /usr/local/lib/python3.10/dist-packages/q1_ros_overlays.pth
RUN PYTHONPATH=/work:/work/primebot/q1 /usr/bin/python3 - <<'PY'
from pathlib import Path
import common.vendor_runtime
import action_recording
from loco_servo import LocoServoCard
from std_msgs.msg import String
from aimdk_msgs.msg import Bms
from audio_msgs.msg import AudioChunk
from ament_index_python.packages import get_package_share_directory
from rclpy.type_support import check_for_type_support

for message in (Bms, AudioChunk, String):
    check_for_type_support(message)
profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
if not profile.is_file():
    raise FileNotFoundError(profile)
PY
RUN cp /usr/local/lib/python3.10/dist-packages/sitecustomize.py \
      /usr/lib/python3/dist-packages/sitecustomize.py
RUN PYTHONPATH=/work:/work/primebot/q1 /usr/bin/python3 -c "import common.vendor_runtime; import action_recording; import rclpy; from aimdk_msgs.msg import Bms; print('Q1 entrypoint imports: ok')"
ENV HOME=/tmp ROS_LOG_DIR=/tmp/q1-ros-log
RUN command -v parec >/dev/null && /bin/bash -ec \
    'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && /usr/bin/python3 -c "from audio_msgs.msg import AudioChunk"'
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null && gst-inspect-1.0 videoscale >/dev/null \
    && /usr/bin/python3 -c "from primebot.q1 import camera_rgb, camera_relay"
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && export PYTHONPATH=\"/work:/work/primebot/q1:${PYTHONPATH:-}\" && exec /usr/bin/python3 /work/primebot/q1/main.py"]
