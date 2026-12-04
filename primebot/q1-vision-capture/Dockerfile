ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
# FFmpeg reads RTSP and writes JPEG/MP4; the shared runtime imports PyYAML.
# Reuse either dependency when the base image already supplies it.
RUN set -eu; \
    set --; \
    if ! command -v ffmpeg >/dev/null; then set -- "$@" ffmpeg; fi; \
    if ! /usr/bin/python3 -c 'import yaml'; then set -- "$@" python3-yaml; fi; \
    if ! dpkg -s ros-humble-sensor-msgs >/dev/null 2>&1; then set -- "$@" ros-humble-sensor-msgs; fi; \
    if [ "$#" -gt 0 ]; then \
        apt-get update; \
        apt-get install -y --no-install-recommends "$@"; \
        rm -rf /var/lib/apt/lists/*; \
    fi
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py media_preview.py vision_capture.py config.yaml primebot/q1-vision-capture/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp RCUTILS_COLORIZED_OUTPUT=0
EXPOSE 15798
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 /work/primebot/q1-vision-capture/main.py"]
