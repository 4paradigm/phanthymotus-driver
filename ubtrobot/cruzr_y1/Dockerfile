ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE} AS audio-builder
WORKDIR /tmp/audio_ws
COPY resource/audio_msgs/ src/audio_msgs/
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install --install-base /opt/cruzr-y1-audio --packages-select audio_msgs

FROM ${ROS_BASE_IMAGE}
ARG PYPI_MIRROR=https://pypi.org/simple/
COPY --from=audio-builder /opt/cruzr-y1-audio/ /opt/cruzr-y1-audio/

WORKDIR /work
COPY common/ /work/common/
COPY head_calibration.py head_camera.py base_geometry.py laser_mount.py laser_self_filter.py loco_receiver.py /work/
COPY main.py joint_contract.py base_servo.py loco_settings.py loco_stream.py controlled_spatial.py spatial_map.py spatial_backend.py camera.py vision_capture.py rpc.py device.py cards.py lift.py chest_panel.py interaction.py canvas_lifecycle.py firmware_rpc.py factory_ros.py native_backend.py native_skills.py telemetry.py external_ros.py reader_process.py smoke_external.py config.yaml driver.yaml requirements.txt /work/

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
COPY common/logsafe.py /deploy/common/logsafe.py

# Resolve lazy card imports with every plugin disabled, without starting ROS or the reader.
RUN export PYTHONDONTWRITEBYTECODE=1 && . /opt/ros/humble/setup.sh && \
    python3 -c 'from tf2_msgs.msg import TFMessage; import main, external_ros, native_backend, rpc; main.build_plugins({}, "build", None)'

EXPOSE 15751
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /opt/cruzr-y1-audio/local_setup.bash && exec python3 /work/main.py"]
