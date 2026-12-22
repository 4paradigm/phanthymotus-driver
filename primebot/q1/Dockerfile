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
# WenQuanYi Micro Hei covers Chinese text while keeping the font payload small.
RUN if ! command -v ffmpeg >/dev/null || ! dpkg -s gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good python3-pil fonts-wqy-microhei >/dev/null 2>&1; then \
      apt-get update && apt-get install -y --no-install-recommends ffmpeg gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good python3-pil fonts-wqy-microhei && rm -rf /var/lib/apt/lists/*; \
    fi
# One Q1 image supports both firmware paths. Keep the SFTP cost independently
# measurable in the registry and reuse the existing media layer on rebuilds.
RUN if ! command -v sftp >/dev/null || ! command -v ssh >/dev/null; then \
      apt-get update && apt-get install -y --no-install-recommends openssh-client && rm -rf /var/lib/apt/lists/*; \
    fi && command -v sftp >/dev/null && command -v ssh >/dev/null && command -v prlimit >/dev/null && ffmpeg -hide_banner -encoders | grep -qw libx264
WORKDIR /work
COPY deploy/service.yml deploy/camera-relay.yml /deploy/
COPY deploy/compose.screen-mp4.yaml /deploy/
COPY common/ common/
COPY camera_rgb.py camera_isp.py camera_relay.py primebot/q1/
COPY main.py battery.py led.py led_robot.py loco_state.py loco.py motion.py relative_motion.py acp.py action_recording.py recording_robot.py \
     vendor_link.py sdk_network.py imu.py imu_source.py preset_postures.py preset_robot.py mic.py tts.py \
     joints.py joints_reader.py skeleton_model.py expression.py speech_face.py screen_speech.py \
     screen_player.py screen_media.py screen_media.html \
     screen_video.py screen_transfer.py screen_fetch.py vision_capture.py config.yaml primebot/q1/
COPY deploy/jetson_main.py /work/primebot/q1/jetson_main.py
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && python3 -B -c "from aimdk_msgs.srv import PlayTts, GetVolume, SetVolume, StopTtsTraceId; from aimdk_msgs.msg import TtsStatus; from rclpy.type_support import check_for_type_support; [check_for_type_support(t) for t in (PlayTts, GetVolume, SetVolume, StopTtsTraceId, TtsStatus)]"'
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# The review runner starts Python directly with its own PYTHONPATH and does
# not source the ROS setup scripts. Expose the overlays through env vars for
# ament/DDS and through a .pth file so imports survive a PYTHONPATH override.
ENV AMENT_PREFIX_PATH=/q1_ws/install/aimdk_msgs:/ros_ws/install/audio_msgs:/ros_ws/install:/opt/ros/humble:$AMENT_PREFIX_PATH \
    LD_LIBRARY_PATH=/q1_ws/install/aimdk_msgs/lib:/ros_ws/install/audio_msgs/lib:/ros_ws/install/lib:/opt/ros/humble/lib:$LD_LIBRARY_PATH \
    ROS_DISTRO=humble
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
RUN PYTHONPATH=/work /usr/bin/python3 - <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from aimdk_msgs.msg import Bms
from rclpy.type_support import check_for_type_support

check_for_type_support(Bms)
if Path("/ros_ws/install").is_dir():
    from audio_msgs.msg import AudioChunk
    check_for_type_support(AudioChunk)
profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
if not profile.is_file():
    raise FileNotFoundError(profile)
PY
ENV HOME=/tmp ROS_LOG_DIR=/tmp/q1-ros-log
# Import both entry points from their deployed directory to catch missing COPY files.
# The guarded __main__ bodies are not executed, so this requires no robot or DDS traffic.
RUN command -v parec >/dev/null && /bin/bash -ec 'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && cd /work/primebot/q1 && /usr/bin/python3 -B -c "from audio_msgs.msg import AudioChunk; import main, jetson_main, speech_face, expression, screen_player, screen_speech, screen_media, tts"'
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null && gst-inspect-1.0 videoscale >/dev/null \
    && /usr/bin/python3 -B -c "from primebot.q1 import camera_rgb, camera_relay"
RUN /usr/bin/python3 -B -c "from io import BytesIO; from pathlib import Path; \
    from primebot.q1 import expression, screen_media; from PIL import Image, ImageFont; \
    assert Path(screen_media.__file__).with_name('screen_media.html').is_file(), 'Q1 drawing workbench missing'; \
    png = screen_media.render_text({'text':'\u6b22\u8fce Q1'}, screen_media.FONT_PATH); \
    assert Image.open(BytesIO(png)).size == (800, 480), 'Q1 screen image dimensions mismatch'; \
    font = ImageFont.truetype(screen_media.FONT_PATH, 48); missing = bytes(font.getmask(chr(0x10ffff))); \
    assert all(mask.getbbox() and bytes(mask) != missing for mask in map(font.getmask, '\u6b22\u8fce\u4e2d\u6587')), 'Q1 font missing required Chinese glyphs'"
EXPOSE 15748
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/main.py"]
