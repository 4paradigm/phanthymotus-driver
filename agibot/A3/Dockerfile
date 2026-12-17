ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f
FROM ${ROS_BASE_IMAGE} AS ros-base
ARG PYPI_MIRROR=https://pypi.org/simple/

# Keep a pristine wheel installation. Only the teleoperation process tree
# needs Pinocchio and NumPy 2. The other cards use the ROS base interpreter.
FROM ros-base AS wheels
COPY requirements-teleop.txt /tmp/requirements-teleop.txt
RUN python3 -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3, 10) else "Revalidate A3 wheel hashes and ROS ABI")' && \
    python3 -m venv --without-pip --system-site-packages /opt/a3-teleop && \
    /opt/a3-teleop/bin/python3 -m pip install --ignore-installed --no-cache-dir --no-compile \
        --require-hashes --only-binary=:all: -i ${PYPI_MIRROR} -r /tmp/requirements-teleop.txt

FROM ros-base AS trimmed
COPY --from=wheels /opt/a3-teleop/ /opt/a3-teleop/
COPY image/runtime_records.py /tmp/runtime_records.py
ENV PATH="/opt/a3-teleop/bin:${PATH}" PYTHONDONTWRITEBYTECODE=1
RUN site="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')" && \
    test -n "$site" && cd "$site" && \
    rm -rf cmeel.prefix/include cmeel.prefix/lib/cmake cmeel.prefix/lib/pkgconfig cmeel.prefix/lib/*.a && \
    test -d cmeel.prefix/lib && \
    if command -v strip >/dev/null 2>&1; then \
        find cmeel.prefix/lib -type f -name '*.so*' -exec strip --strip-unneeded --preserve-dates {} +; \
    else echo 'A3: strip unavailable, retaining ELF symbols'; fi && \
    python3 /tmp/runtime_records.py && python3 -m pip check

FROM ros-base AS driver
ARG A3_AIMDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/a3_aimdk-3.2.0-py3-none-any.whl
ARG A3_AIMDK_SHA256=2ce4ede82a5e82f4724414c0cb82f9966538b7232eef6cf70c96c1b6dd55edb4

# The robot publishes Jazzy ROS types. Keep the main participant on FastDDS so
# its type-hash negotiation matches the robot; the isolated domain-42 bridge
# also uses FastDDS in its child workers. The base image already provides the
# FastDDS RMW, so no extra apt package is needed here.

# A3 has no vendored msgs package to colcon-build (unlike X2's aimdk_msgs zip).
# Fetch the official AimDK wheel from COS at build time instead of committing a
# binary artifact to Git. ros2_plugin_proto remains built from this source tree.
# Camera conversion is performed by the host Jazzy relay in the deployed
# service. The driver uses Pillow only for the map PNGs from the A3 RPCs.
# A manually selected non-relay development run must provide OpenCV in
# that interpreter before using the local re-encoding fallback.
COPY requirements.txt /tmp/agibot-a3-requirements.txt
RUN python3 -c "import urllib.request; urllib.request.urlretrieve('${A3_AIMDK_URL}', '/tmp/a3_aimdk-3.2.0-py3-none-any.whl')" && \
    echo "${A3_AIMDK_SHA256}  /tmp/a3_aimdk-3.2.0-py3-none-any.whl" | sha256sum -c - && \
    pip3 install --no-cache-dir -i ${PYPI_MIRROR} -r /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl && \
    rm -f /tmp/agibot-a3-requirements.txt /tmp/a3_aimdk-3.2.0-py3-none-any.whl
COPY audio_msgs/ /tmp/a3_ws/src/audio_msgs/
COPY ros2_plugin_proto/ /tmp/a3_ws/src/ros2_plugin_proto/
RUN cd /tmp/a3_ws && \
    if [ -f /opt/ros/jazzy/setup.sh ]; then . /opt/ros/jazzy/setup.sh; else . /opt/ros/humble/setup.sh; fi && \
    colcon build --packages-select audio_msgs ros2_plugin_proto --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf src build log

WORKDIR /work
# vision_capture muxes H.264/AAC with ffmpeg.  The shared ros-base image only
# has unsigned apt sources, so ffmpeg comes from the imageio-ffmpeg wheel pinned
# by hash in requirements.media.lock (see that file).  pip fetches it from the
# same ${PYPI_MIRROR} as the other wheels and --require-hashes refuses any file
# whose sha256 differs.  av_recording.py locates the binary through
# imageio_ffmpeg.get_ffmpeg_exe(); the build fails if it lacks either encoder.
COPY requirements.media.lock /tmp/agibot-a3-requirements.media.lock
RUN pip3 install --no-cache-dir --no-deps --require-hashes --only-binary=:all: \
        --progress-bar off -i ${PYPI_MIRROR} -r /tmp/agibot-a3-requirements.media.lock && \
    rm -f /tmp/agibot-a3-requirements.media.lock && \
    python3 -c "import imageio_ffmpeg, subprocess; out = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-encoders'], check=True, capture_output=True, text=True).stdout; missing = [name for name in (' libx264 ', ' aac ') if name not in out]; assert not missing, f'ffmpeg lacks encoders {missing}'"
COPY --from=trimmed /opt/a3-teleop/ /opt/a3-teleop/
COPY common/ /work/common/
COPY main.py device.py cameras.py face_play.py spatial_cloud.py vision_capture.py av_recording.py media_collect.py latest_frames.py domain_bridge.py skill_state.py config.yaml driver.yaml /work/agibot/A3/
# The repository's sibling-import check requires explicit source names.
# A3 image tests compare this list with all runtime teleop_*.py files.
COPY teleop_bridge.py teleop_card.py teleop_executor.py teleop_kinematics.py teleop_local_ik.py teleop_mapping.py teleop_output.py teleop_pipeline.py teleop_process.py teleop_selfcheck.py teleop_session.py teleop_trace.py teleop_worker.py /work/agibot/A3/
COPY teleop_motion_player.py teleop_replay.py teleop_trajectory.py teaching.py prepare_joint_msgs.sh start.sh /work/agibot/A3/
COPY skill_workbench/ /work/agibot/A3/skill_workbench/
COPY zenoh_bridge.sh jazzy_relay.py jazzy_relay.sh /work/agibot/A3/
RUN chmod 0755 /work/agibot/A3/zenoh_bridge.sh /work/agibot/A3/jazzy_relay.sh \
               /work/agibot/A3/start.sh /work/agibot/A3/prepare_joint_msgs.sh
COPY resource/ /work/agibot/A3/resource/
# service.yml must be INSIDE the image (12th PR review): Agent Core extracts the
# deployment fragment from the driver image and merges it into the host's unified
# /opt/phanthy-motus/docker-compose.yml (README_dev deployment contract). Without
# this COPY the deployment silently falls back to legacy `docker run` — no host
# networking, no /agibot-devkit mount (so the wheel/ros2_plugin_proto CMD paths
# never run and the command cards stay withheld/degraded in production), no log
# rotation, no DDS profile.
COPY deploy/ /deploy/
# RCUTILS_COLORIZED_OUTPUT=0: rclpy logging must not emit ANSI color codes —
# logsafe scrubs them anyway, but the fleet contract (README_dev, 11 drivers)
# is to keep raw rclpy output plain so every consumer sees identical records.
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 PYTHONPATH=/work
# Interactive tools and image tests use the numerical interpreter. start.sh
# selects the stock interpreter for the main driver and its non-teleop cards.
ENV PATH="/opt/a3-teleop/bin:${PATH}"
RUN PYTHONDONTWRITEBYTECODE=1 /bin/bash -c 'set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; /usr/bin/python3 -m agibot.A3.teleop_selfcheck --driver; python3 -m pip check; python3 -m agibot.A3.teleop_selfcheck --image'
EXPOSE 15719
CMD ["/bin/bash", "/work/agibot/A3/start.sh"]
