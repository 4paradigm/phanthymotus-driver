# The target Helios already caches this JetPack 6.1-compatible perception image.
# An override must provide the matching plugins/, utils/, ROS messages and TRT.
ARG PERCEPTION_BASE_IMAGE=local/phanthy-motus/perception:jp61-combo-vop-action-gesture-overlay-20261201
FROM ${PERCEPTION_BASE_IMAGE}
WORKDIR /work
COPY pose.py /work/plugins/pose.py
COPY config.yaml /work/helios-pose.yaml
COPY start.sh /work/helios-pose-start.sh
ENV CONFIG_PATH=/work/helios-pose.yaml PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
RUN python3 -m py_compile /work/plugins/pose.py
CMD ["/bin/bash", "/work/helios-pose-start.sh"]
