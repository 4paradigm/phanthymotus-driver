ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
ARG UBUNTU_PORTS_MIRROR
ARG PYPI_MIRROR
ARG PIP_INDEX_URL
COPY requirements.txt /tmp/q1-navi-requirements.txt
RUN set -eu; \
    missing=""; \
    if /usr/bin/python3 -c "import cv2" 2>/dev/null; then \
      opencv_missing=0; \
      echo "OpenCV is already available in ros-base; skipping the wheel install."; \
    else \
      opencv_missing=1; \
      echo "OpenCV is missing from ros-base; installing the pinned headless wheel."; \
    fi; \
    for package in python3-numpy ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp; do \
      if ! dpkg -s "$package" >/dev/null 2>&1; then missing="$missing $package"; fi; \
    done; \
    if [ "$opencv_missing" -eq 1 ] && ! dpkg -s python3-pip >/dev/null 2>&1; then \
      missing="$missing python3-pip"; \
    fi; \
    if [ -n "$missing" ]; then \
      if [ -n "${UBUNTU_PORTS_MIRROR:-}" ]; then \
        sed -i "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_PORTS_MIRROR%/}|g" /etc/apt/sources.list; \
      fi; \
      apt-get -o APT::Update::Error-Mode=any update; \
      apt-get install -y --no-install-recommends $missing; \
      rm -rf /var/lib/apt/lists/*; \
    fi; \
    if [ "$opencv_missing" -eq 1 ]; then \
      install_opencv() { \
        timeout -k 5s 180s /usr/bin/python3 -m pip install \
          --index-url "$1" --timeout 20 --retries 2 --progress-bar on --no-cache-dir \
          --only-binary=:all: --no-deps --require-hashes -r /tmp/q1-navi-requirements.txt; \
      }; \
      if [ -n "${PIP_INDEX_URL:-}" ]; then \
        install_opencv "$PIP_INDEX_URL"; \
      elif ! install_opencv "${PYPI_MIRROR:-https://pypi.org/simple/}"; then \
        echo "OpenCV install failed on the primary index. Trying the Tsinghua mirror."; \
        install_opencv https://mirrors.tuna.tsinghua.edu.cn/pypi/web/simple; \
      fi; \
    fi; \
    rm -f /tmp/q1-navi-requirements.txt
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py preview.py primebot/q1_navi_preview/
COPY vendor/ primebot/q1_navi_preview/vendor/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15787
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -m primebot.q1_navi_preview.main"]
