FROM bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
ARG UBUNTU_MIRROR=https://mirrors.cloud.tencent.com/ubuntu-ports
ARG PYPI_MIRROR=https://pypi.org/simple/
WORKDIR /work
RUN sed -i "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_MIRROR}|g" /etc/apt/sources.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-pip curl libegl1 libgles2 libegl-mesa0 libgl1 libglib2.0-0 libportaudio2 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir -i "${PYPI_MIRROR}" \
        mediapipe==1.2.3 opencv-contrib-python==5.1.0.95 numpy==2.2.6 pyyaml==6.0.3
RUN mkdir -p models && curl -fLsS --retry 3 \
    https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task -o models/pose.task \
    && curl -fLsS --retry 3 \
    https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task -o models/hand.task
COPY common/ /work/common/
COPY main.py perception.py tracking.py config.yaml /work/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1
CMD ["bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 /work/main.py"]
