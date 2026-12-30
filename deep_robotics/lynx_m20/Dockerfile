ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEEP_ROBOTICS_MSG_REV=a0d1a29eec5c4db5a9107595bb51e3be8122b86c
ARG DEEP_ROBOTICS_MSG_SHA256=1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537
ARG PYPI_MIRROR=https://pypi.org/simple/
# NumPy validates and samples dense PointCloud2 frames without a Python loop over points.
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-numpy python3-yaml python3-colcon-common-extensions ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*
# Pin Requests for per-device TLS. Validate the system YAML parser against the shipped config below.
COPY requirements.txt /tmp/lynx-m20-requirements.txt
RUN pip3 install --no-compile --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/lynx-m20-requirements.txt && \
    rm /tmp/lynx-m20-requirements.txt
COPY deep-robotics-msg-${DEEP_ROBOTICS_MSG_REV}.zip /tmp/deep-robotics-msg.zip
RUN echo "${DEEP_ROBOTICS_MSG_SHA256}  /tmp/deep-robotics-msg.zip" | sha256sum -c - && \
    mkdir -p /lynx_m20_ws/src && \
    python3 -m zipfile -e /tmp/deep-robotics-msg.zip /tmp/deep-robotics-msg-unpacked && \
    mv /tmp/deep-robotics-msg-unpacked/deep-robotics-msg-${DEEP_ROBOTICS_MSG_REV} /lynx_m20_ws/src/deep-robotics-msg && \
    . /opt/ros/humble/setup.sh && cd /lynx_m20_ws && colcon build --packages-select drdds && \
    /bin/bash -c 'source /ros_ws/install/setup.bash && source /lynx_m20_ws/install/setup.bash && python3 -B -c "from requests.adapters import HTTPAdapter; assert callable(HTTPAdapter.build_connection_pool_key_attributes); from audio_msgs.msg import AudioChunk; AudioChunk()"' && \
    rm -rf /tmp/deep-robotics-msg.zip /tmp/deep-robotics-msg-unpacked
WORKDIR /work
COPY common/ /work/common/
# tests/test_dockerfile_copies.py checks sibling imports against literal names.
COPY main.py device.py basic_server.py domain_bridge.py m20_model.py battery.py battery_plugin.py gas_sensor.py config.yaml driver.yaml fastdds-robot.xml.in audio_common.py audio_session.py hikvision_audio.py hikvision_capture.py hikvision_client.py microphone.py /work/deep_robotics/lynx_m20/
# Ship with audio off. Use runtime flags for approved trials per acceptance/hikvision-audio.md.
RUN python3 -B -c 'import sys, yaml; cfg = yaml.safe_load(sys.stdin); \
    assert cfg["microphone"]["enabled"] is False, "microphone.enabled must default to false"; \
    assert cfg["audio"]["hikvision"]["exclusive"] is False, "audio.hikvision.exclusive must default to false"' < /work/deep_robotics/lynx_m20/config.yaml
COPY resource/ /work/deep_robotics/lynx_m20/resource/
COPY deploy/ /deploy/
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 RCUTILS_COLORIZED_OUTPUT=0 PYTHONUNBUFFERED=1 PYTHONPATH=/work
EXPOSE 15716
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /lynx_m20_ws/install/setup.bash && exec python3 /work/deep_robotics/lynx_m20/main.py"]
