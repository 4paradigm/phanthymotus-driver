ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
ARG UBUNTU_PORTS_MIRROR
ARG PYPI_MIRROR
ARG PIP_INDEX_URL
COPY opencv-requirements.txt /tmp/q1-navi-opencv-requirements.txt
RUN set -eu; \
    missing=""; \
    installed() { \
      [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null)" = installed ]; \
    }; \
    if /usr/bin/python3 -c "import cv2" 2>/dev/null; then \
      opencv_missing=0; \
      echo "OpenCV is already available in ros-base; skipping the wheel install."; \
    else \
      opencv_missing=1; \
      echo "OpenCV is missing from ros-base; installing the pinned headless wheel."; \
    fi; \
    for package in python3-numpy ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp; do \
      if installed "$package"; then \
        echo "Reusing $package from the base image."; \
      else \
        missing="$missing $package"; \
      fi; \
    done; \
    if [ "$opencv_missing" -eq 1 ] && ! installed python3-pip; then \
      missing="$missing python3-pip"; \
    fi; \
    if [ -n "$missing" ]; then \
      echo "Installing missing packages:$missing"; \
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
          --only-binary=:all: --no-deps --require-hashes -r /tmp/q1-navi-opencv-requirements.txt; \
      }; \
      if [ -n "${PIP_INDEX_URL:-}" ]; then \
        install_opencv "$PIP_INDEX_URL"; \
      elif ! install_opencv "${PYPI_MIRROR:-https://pypi.org/simple/}"; then \
        echo "OpenCV install failed on the primary index. Trying the Tsinghua mirror."; \
        install_opencv https://mirrors.tuna.tsinghua.edu.cn/pypi/web/simple; \
      fi; \
    fi; \
    rm -f /tmp/q1-navi-opencv-requirements.txt
RUN /bin/bash -ec 'source /opt/ros/humble/setup.bash && \
    ros2 pkg prefix rmw_fastrtps_cpp && \
    /usr/bin/python3 -c "import rclpy; from sensor_msgs.msg import CompressedImage; from std_msgs.msg import String; import cv2, numpy as np; ok, _ = cv2.imencode(\".jpg\", np.zeros((8, 8, 3), dtype=np.uint8)); assert ok"'
WORKDIR /work
COPY deploy/service.yml /deploy/service.yml
COPY common/ common/
COPY main.py preview.py primebot/q1_navi_preview/
COPY vendor/ primebot/q1_navi_preview/vendor/
ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
EXPOSE 15787
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -m primebot.q1_navi_preview.main"]
