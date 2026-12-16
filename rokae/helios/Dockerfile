# Build with driver files + common/ in the context (the build.sh convention).
# Use the established driver base; do not carry Core or its virtualenv.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
# The base image's apt source (mirrors.tencentyun.com) only resolves inside Tencent Cloud;
# same override as deep_robotics/s10_pro and chasing/qianjiao_p200_pro.
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports

# audio_msgs/AudioChunk (audio/pcm-16k) is built in a separate stage, as in deep_robotics/s10_pro.
FROM ${ROS_BASE_IMAGE} AS audio-msgs
ARG UBUNTU_MIRROR
RUN set -eu; package=python3-colcon-common-extensions; \
    if [ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]; then \
      find /etc/apt \( -name '*.list' -o -name '*.sources' \) -type f -exec sed -i \
        -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + && \
      apt-get update && apt-get install -y --no-install-recommends "$package" && rm -rf /var/lib/apt/lists/*; \
    fi
COPY audio_msgs/ /audio_ws/src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && cd /audio_ws && colcon build --packages-select audio_msgs && rm -rf build log src

FROM ${ROS_BASE_IMAGE} AS helios-runtime
WORKDIR /driver
ARG UBUNTU_MIRROR
RUN find /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) \
    -exec sed -i -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + \
    && apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 \
       -o Acquire::https::Timeout=20 -o APT::Update::Error-Mode=any update \
    && apt-get install -y --no-install-recommends \
    gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    && rm -rf /var/lib/apt/lists/*
# ALSA tools for the mic/speaker cards, in their own layer so the camera layer above stays
# identical to (and cached with) the camera build.
RUN apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 \
       -o Acquire::https::Timeout=20 -o APT::Update::Error-Mode=any update \
    && apt-get install -y --no-install-recommends alsa-utils \
    && rm -rf /var/lib/apt/lists/*
COPY --from=audio-msgs /audio_ws/install /audio_ws/install
COPY requirements.txt /driver/rokae/helios/requirements.txt
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /driver/rokae/helios/requirements.txt
# The depth and IMU cards share the Orbbec SDK core library and device configuration.
ARG ORBBEC_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/orbbec/OrbbecSDK_v2.9.3_202607151523_2f6561c_linux_arm64.tar.gz
ARG ORBBEC_SDK_SHA256=ce2c476c283b932181b04daf44debadff9e4a743344bd69eecf34f8c18009ac1
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${ORBBEC_SDK_URL}', '/tmp/orbbec-sdk.tar.gz')" \
    && echo "${ORBBEC_SDK_SHA256}  /tmp/orbbec-sdk.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/orbbec-sdk \
    && tar -xzf /tmp/orbbec-sdk.tar.gz -C /opt/orbbec-sdk --strip-components=2 --wildcards \
       '*/lib/libOrbbecSDK.so.2.9.3' '*/lib/OrbbecSDKConfig.xml' \
    && rm /tmp/orbbec-sdk.tar.gz \
    && sed -i -E 's#<FileLogLevel>[0-9]+</FileLogLevel>#<FileLogLevel>5</FileLogLevel>#' \
       /opt/orbbec-sdk/OrbbecSDKConfig.xml
# The VMR bindings (odometry, localization, exception, nav speed control) need CPython 3.12 on arm64; the ROS process keeps the base
# interpreter. Both archives are re-hosted on COS: python-build-standalone 20261110 and
# the vendor VMR client runtime.
ARG SDK_PYTHON_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/rokae/cpython-3.12.16-20261110-aarch64-unknown-linux-gnu-install_only_stripped.tar.gz
ARG SDK_PYTHON_SHA256=b6a41defec4975d94b4ff1950236e7383e5c02ba40ea48c9ec33c66087a35aab
ARG VMR_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/rokae/vmr-runtime-2.1.51-linux-aarch64-cp312.tar.gz
ARG VMR_SDK_SHA256=ff0cbf6eaa12c1ff8e57e1eddc6b163a7ee83054907830014a6b32c9e813054c
RUN python3 -c "import urllib.request as u; u.urlretrieve('${SDK_PYTHON_URL}', '/tmp/sdk-python.tar.gz'); u.urlretrieve('${VMR_SDK_URL}', '/tmp/vmr-sdk.tar.gz')" \
    && printf '%s  %s\n' "${SDK_PYTHON_SHA256}" /tmp/sdk-python.tar.gz "${VMR_SDK_SHA256}" /tmp/vmr-sdk.tar.gz | sha256sum -c - \
    && mkdir -p /opt/sdk-python /opt/vmr-sdk \
    && tar -xzf /tmp/sdk-python.tar.gz -C /opt/sdk-python --strip-components=1 \
    && tar -xzf /tmp/vmr-sdk.tar.gz -C /opt/vmr-sdk \
    && rm /tmp/sdk-python.tar.gz /tmp/vmr-sdk.tar.gz \
    && PYTHONPATH=/opt/vmr-sdk/lib LD_LIBRARY_PATH=/opt/vmr-sdk/lib /opt/sdk-python/bin/python3.12 -BP \
       -c 'import exception, localization, nav, odometry, py_client_common'
COPY common/__init__.py common/vendor_runtime.py common/logsafe.py common/camera_info.py common/odom.py /driver/common/
COPY __init__.py main.py device.py model.py feedback.py battery.py camera.py camera_capture.py audio.py chassis_battery_pb2.py config.yaml driver.yaml /driver/rokae/helios/
COPY odometry.py chassis_pose_pb2.py sdk_odometry.py sdk_odometry_worker.py relative_move.py relative_move_worker.py /driver/rokae/helios/
COPY depth.py orbbec.py /driver/rokae/helios/
COPY imu.py imu_orbbec.py imu_orientation.py joint_move.py joint_controller.py /driver/rokae/helios/
COPY inex_sdk_rpc.py inex_sdk_worker.py /driver/rokae/helios/
COPY arm_teach.py teach_inex.py teach_store.py trajectory_teach.py trajectory_data.py teach_servo.py teach_tracking.py /driver/rokae/helios/
COPY resource/ /driver/rokae/helios/resource/
COPY deploy/ /deploy/
ENV PYTHONPATH=/driver PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null && command -v aplay >/dev/null && command -v arecord >/dev/null \
    && test -s /opt/orbbec-sdk/OrbbecSDKConfig.xml \
    && python3 -c "import ctypes; ctypes.CDLL('/opt/orbbec-sdk/libOrbbecSDK.so.2.9.3')" \
    && /bin/bash -c 'source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && python3 -c "import rokae.helios.main; import rclpy; from audio_msgs.msg import AudioChunk"'
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && exec python3 -m rokae.helios.main"]

# Keep the standard runtime available as an explicit, card-free target.
FROM helios-runtime AS production

# TEST BRANCH ONLY: Bot builds the last stage unless a target is specified.
FROM helios-runtime AS servo-validation
LABEL org.opencontainers.image.description="Helios ServoL validation only - not for production"
COPY servo_eef.py eef_test_source.py validation_main.py /driver/rokae/helios/
COPY common/control/__init__.py common/control/descriptor.py common/control/rotation.py common/control/sink.py /driver/common/control/
RUN printf '\n  - {name: servo_eef, type: actuator}\n  - {name: eef_test_source, type: actuator}\n' >> /driver/rokae/helios/driver.yaml \
    && sed -i '/^  environment:/a\    - HELIOS_SERVO_EEF_ENABLED=${HELIOS_SERVO_EEF_ENABLED:-0}' /deploy/service.yml \
    && grep -q 'HELIOS_SERVO_EEF_ENABLED=' /deploy/service.yml \
    && /bin/bash -c 'source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && python3 -m rokae.helios.validation_main --check'
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /audio_ws/install/setup.bash && exec python3 -m rokae.helios.validation_main"]
