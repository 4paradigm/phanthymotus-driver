# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

# ── Stage 1: build or fetch elite_cs_sdk wheel ────────────────────────────────
FROM ${ROS_BASE_IMAGE} AS sdk-builder

ARG PYPI_MIRROR=https://pypi.org/simple/
ARG UBUNTU_APT_MIRROR=
# Optional prebuilt wheel URL (e.g. hosted on COS). When set, skips C++ compilation.
ARG ELITE_CS_SDK_WHEEL_URL=
ARG ELITE_CS_SDK_WHEEL_SHA256=
# Pinned upstream revisions used for multi-stage source compilation when no COS wheel URL is given.
ARG ELITE_CS_SDK_REPO_URL=https://github.com/Elite-Robots/Elite_Robots_CS_SDK.git
ARG ELITE_CS_SDK_REF=1.4.7
ARG ELITE_CS_SDK_PY_REPO_URL=https://github.com/Elite-Robots/Elite_Robots_CS_SDK_Python.git
ARG ELITE_CS_SDK_PY_REF=1.0.0

RUN set -eu; mkdir -p /tmp/wheels; \
    if [ -n "${ELITE_CS_SDK_WHEEL_URL}" ]; then \
        if [ -z "${ELITE_CS_SDK_WHEEL_SHA256}" ]; then \
            echo "ERROR: ELITE_CS_SDK_WHEEL_SHA256 is required when ELITE_CS_SDK_WHEEL_URL is set" >&2; \
            exit 1; \
        fi; \
        python3 -c "import urllib.request; urllib.request.urlretrieve('${ELITE_CS_SDK_WHEEL_URL}', '/tmp/wheels/elite_cs_sdk.whl')"; \
        echo "${ELITE_CS_SDK_WHEEL_SHA256}  /tmp/wheels/elite_cs_sdk.whl" | sha256sum -c -; \
    else \
        if [ -n "${UBUNTU_APT_MIRROR}" ]; then \
            sed -i -e "s|http://mirrors.tencentyun.com/ubuntu-ports|${UBUNTU_APT_MIRROR}|g" \
                   -e "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_APT_MIRROR}|g" /etc/apt/sources.list; \
        fi; \
        apt-get update && apt-get install -y --no-install-recommends \
            build-essential cmake git ca-certificates python3-dev python3-pip \
            libboost-dev libboost-system-dev && \
        rm -rf /var/lib/apt/lists/*; \
        python3 -m pip install --no-cache-dir -i "${PYPI_MIRROR}" \
            setuptools wheel build pybind11 pybind11-stubgen; \
        git clone --depth 1 --branch "${ELITE_CS_SDK_REF}" "${ELITE_CS_SDK_REPO_URL}" /tmp/Elite_Robots_CS_SDK; \
        git clone --depth 1 --branch "${ELITE_CS_SDK_PY_REF}" "${ELITE_CS_SDK_PY_REPO_URL}" /tmp/Elite_Robots_CS_SDK_Python; \
        cmake -S /tmp/Elite_Robots_CS_SDK_Python -B /tmp/Elite_Robots_CS_SDK_Python/build \
            -DCMAKE_BUILD_TYPE=Release \
            -DELITE_CS_SDK_REPO=/tmp/Elite_Robots_CS_SDK \
            -DELITE_COMPILE_KIN_PLUGIN=OFF \
            -DELITE_COMPILE_POSE_ALG_PLUGIN=OFF \
            -DPython3_EXECUTABLE="$(which python3)"; \
        cmake --build /tmp/Elite_Robots_CS_SDK_Python/build --parallel "$(nproc)" --target python_wheel; \
        cp /tmp/Elite_Robots_CS_SDK_Python/dist/elite_cs_sdk-*.whl /tmp/wheels/; \
        rm -rf /tmp/Elite_Robots_CS_SDK /tmp/Elite_Robots_CS_SDK_Python; \
    fi

# ── Stage 2: minimal runtime image ────────────────────────────────────────────
FROM ${ROS_BASE_IMAGE}

ARG PYPI_MIRROR=https://pypi.org/simple/

WORKDIR /work
COPY requirements.txt /work/elite_robots/armcafe/requirements.txt
COPY --from=sdk-builder /tmp/wheels/ /tmp/wheels/
# Reuse distro PyYAML from ros-base when importable to avoid redundant pip layers;
# always install the built/fetched elite_cs_sdk wheel and verify both import cleanly.
RUN set -eu; \
    if ! python3 -c 'import yaml' 2>/dev/null; then \
        python3 -m pip install --no-cache-dir -i "${PYPI_MIRROR}" -r /work/elite_robots/armcafe/requirements.txt; \
    fi; \
    python3 -m pip install --no-cache-dir --no-deps /tmp/wheels/*.whl; \
    rm -rf /tmp/wheels; \
    python3 -c 'import yaml, elite_cs_sdk'

COPY common/ /work/common/
COPY __init__.py main.py ownership.py completion.py model.py coffee_client.py coffee_plugin.py arm_client.py arm_plugin.py config.yaml driver.yaml /work/elite_robots/armcafe/
COPY resource/ /work/elite_robots/armcafe/resource/
COPY deploy/ /deploy/

ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/elite_robots/armcafe/main.py"]
