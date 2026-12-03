# Build with driver files + common/ in the context (the build.sh convention).
# Use the established driver base; do not carry Core or its virtualenv.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
WORKDIR /driver
# The base image's apt source (mirrors.tencentyun.com) only resolves inside Tencent Cloud;
# same override as deep_robotics/s10_pro and chasing/qianjiao_p200_pro.
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports
RUN find /etc/apt -type f \( -name '*.list' -o -name '*.sources' \) \
    -exec sed -i -e "s|https\?://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" {} + \
    && apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 \
       -o Acquire::https::Timeout=20 -o APT::Update::Error-Mode=any update \
    && apt-get install -y --no-install-recommends \
    curl gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /driver/rokae/helios/requirements.txt
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /driver/rokae/helios/requirements.txt
# Official Orbbec SDK v2.9.3 arm64 release, re-hosted on COS. The IMU card needs
# only the core library and its device configuration.
ARG ORBBEC_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/orbbec/OrbbecSDK_v2.9.3_202607151523_2f6561c_linux_arm64.tar.gz
ARG ORBBEC_SDK_SHA256=ce2c476c283b932181b04daf44debadff9e4a743344bd69eecf34f8c18009ac1
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${ORBBEC_SDK_URL}', '/tmp/orbbec-sdk.tar.gz')" \
    && echo "${ORBBEC_SDK_SHA256}  /tmp/orbbec-sdk.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/orbbec-sdk \
    && tar -xzf /tmp/orbbec-sdk.tar.gz -C /opt/orbbec-sdk --strip-components=2 --wildcards \
       '*/lib/libOrbbecSDK.so.2.9.3' '*/lib/OrbbecSDKConfig.xml' \
    && rm /tmp/orbbec-sdk.tar.gz
# The VMR bindings require CPython 3.12 on arm64; the ROS process uses the base interpreter.
ARG SDK_PYTHON_ARCHIVE=cpython-3.12.16%2B20261110-aarch64-unknown-linux-gnu-install_only_stripped.tar.gz
ARG SDK_PYTHON_SHA256=b6a41defec4975d94b4ff1950236e7383e5c02ba40ea48c9ec33c66087a35aab
RUN (curl -fL --connect-timeout 10 --max-time 120 -o /tmp/sdk-python.tar.gz \
         "https://registry.npmmirror.com/-/binary/python-build-standalone/20261110/${SDK_PYTHON_ARCHIVE}" || \
     curl -fL --connect-timeout 10 --max-time 180 -o /tmp/sdk-python.tar.gz \
         "https://github.com/astral-sh/python-build-standalone/releases/download/20261110/${SDK_PYTHON_ARCHIVE}") \
    && echo "${SDK_PYTHON_SHA256}  /tmp/sdk-python.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/sdk-python \
    && tar -xzf /tmp/sdk-python.tar.gz -C /opt/sdk-python --strip-components=1 \
    && rm /tmp/sdk-python.tar.gz
ARG VMR_SDK_URL=https://github.com/Ls12325/phanthymotus-driver/releases/download/helios-vmr-runtime-a3e880509086/vmr-runtime-linux-aarch64-cp312.tar.gz
ARG VMR_SDK_SHA256=a3e880509086ef4624eb0156e4ab7f90ca5f3a0115c8e3bf5c9eefa2319de630
RUN curl -fL --retry 2 --connect-timeout 10 --max-time 60 -o /tmp/vmr-sdk.tar.gz "${VMR_SDK_URL}" \
    && echo "${VMR_SDK_SHA256}  /tmp/vmr-sdk.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/vmr-sdk \
    && tar -xzf /tmp/vmr-sdk.tar.gz -C /opt/vmr-sdk \
    && rm /tmp/vmr-sdk.tar.gz \
    && PYTHONPATH=/opt/vmr-sdk/lib LD_LIBRARY_PATH=/opt/vmr-sdk/lib /opt/sdk-python/bin/python3.12 -BP \
       -c 'from odometry import has_odom_dev, odom_state; from py_client_common import ClientConfig, init_client'
COPY common/__init__.py common/vendor_runtime.py common/logsafe.py common/camera_info.py common/odom.py /driver/common/
COPY __init__.py main.py device.py model.py feedback.py battery.py camera.py camera_capture.py chassis_battery_pb2.py config.yaml driver.yaml /driver/rokae/helios/
COPY odometry.py chassis_pose_pb2.py sdk_odometry.py sdk_odometry_worker.py /driver/rokae/helios/
COPY imu.py imu_orbbec.py imu_orientation.py /driver/rokae/helios/
COPY resource/ /driver/rokae/helios/resource/
COPY deploy/ /deploy/
ENV PYTHONPATH=/driver PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
RUN gst-inspect-1.0 v4l2src >/dev/null && gst-inspect-1.0 jpegenc >/dev/null \
    && gst-inspect-1.0 videorate >/dev/null \
    && test -f /opt/orbbec-sdk/libOrbbecSDK.so.2.9.3 && test -f /opt/orbbec-sdk/OrbbecSDKConfig.xml \
    && /bin/bash -c 'source /opt/ros/humble/setup.bash && python3 -c "import rokae.helios.main; import rclpy"'
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m rokae.helios.main"]
