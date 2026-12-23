ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
WORKDIR /driver
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple
RUN mkdir -p /run/helios-core-ca
COPY requirements.txt /driver/rokae/helios_home/requirements.txt
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r /driver/rokae/helios_home/requirements.txt
COPY common/__init__.py common/vendor_runtime.py common/logsafe.py /driver/common/
COPY __init__.py main.py card.py store.py charger.py chassis_battery_pb2.py vmr_client.py vmr_worker.py dock_align.py dock_vision.py dock_track.py chassis_probe.py registration.py config.yaml driver.yaml /driver/rokae/helios_home/
COPY deploy/ /deploy/
ENV PYTHONPATH=/driver PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 RCUTILS_COLORIZED_OUTPUT=0
CMD ["python3", "-m", "rokae.helios_home.main"]
