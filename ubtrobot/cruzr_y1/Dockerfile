ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE} AS audio-builder
WORKDIR /tmp/audio_ws
COPY resource/audio_msgs/ src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install --install-base /opt/cruzr-y1-audio --packages-select audio_msgs

FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
# The base image's apt mirror resolves only inside the Tencent VPC, as phanthy/office says too.
ARG UBUNTU_MIRROR=http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports
# ssh, ssh-keygen and ssh-keyscan, for the teach card to reach the motion board;
# installed only when the base image does not have them yet.
RUN set -eu; \
    cp -a /etc/apt /tmp/apt-sources.before-install; \
    grep -RIl 'mirrors.tencentyun.com/ubuntu-ports' /etc/apt 2>/dev/null | \
        xargs -r sed -i "s#https*://mirrors[.]tencentyun[.]com/ubuntu-ports#${UBUNTU_MIRROR}#g"; \
    if [ "$(dpkg-query -W -f='${Status}' openssh-client 2>/dev/null || true)" != "install ok installed" ]; then \
        apt-get update && apt-get install -y --no-install-recommends openssh-client && rm -rf /var/lib/apt/lists/*; \
    fi; \
    rm -rf /etc/apt; \
    mv /tmp/apt-sources.before-install /etc/apt
COPY --from=audio-builder /opt/cruzr-y1-audio/ /opt/cruzr-y1-audio/

WORKDIR /work
COPY common/ /work/common/
COPY main.py teach.py board_login.py board_follow.py board_play.py board_home.py arm_follow.py arm_home.py armlink.py wrist_coupling.py arm_collision.py arm_model.py joint_contract.py base_servo.py controlled_spatial.py spatial_map.py spatial_backend.py camera.py vision_capture.py rpc.py device.py cards.py lift.py chest_panel.py interaction.py canvas_lifecycle.py firmware_rpc.py factory_ros.py native_backend.py native_skills.py telemetry.py external_ros.py reader_process.py smoke_external.py config.yaml driver.yaml requirements.txt /work/

RUN python3 -m pip install --no-cache-dir --index-url "${PYPI_MIRROR}" --timeout 120 --retries 5 -r /work/requirements.txt

# Use the same standalone ARM64 H.264 encoder as the other vision_capture cards.
RUN python3 -m pip install --no-cache-dir --index-url "${PYPI_MIRROR}" --no-deps \
        --only-binary=:all: --require-hashes -r /work/common/requirements.media.lock && \
    python3 -c "import imageio_ffmpeg, subprocess; subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-nostdin', '-v', 'error', '-f', 'lavfi', '-i', 'color=size=16x16', '-frames:v', '1', '-c:v', 'libx264', '-f', 'null', '-'], check=True)"

ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/dds-local.xml
ENV PYTHONPATH=/work
ENV PYTHONUNBUFFERED=1
ENV RCUTILS_COLORIZED_OUTPUT=0

COPY dds-local.xml /opt/phanthy-motus/dds-local.xml
COPY deploy/ /deploy/
COPY protocol/ /work/protocol/
COPY resource/cruzr_y1.urdf /work/resource/cruzr_y1.urdf
COPY resource/motion_presets.json /work/resource/motion_presets.json
COPY resource/follow_runner.py resource/play_runner.py resource/home_runner.py resource/arm_link.c /work/resource/
# The factory motion container is not guaranteed to keep gcc across image
# updates. Build the small shared object here and ship it with the payload.
RUN gcc -O2 -Wall -Wextra -shared -fPIC -o /work/resource/arm_link.so \
        /work/resource/arm_link.c -lpthread
COPY common/logsafe.py /deploy/common/logsafe.py

EXPOSE 15751
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /opt/cruzr-y1-audio/local_setup.bash && exec python3 /work/main.py"]
