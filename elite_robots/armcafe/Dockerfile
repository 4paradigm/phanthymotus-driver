# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest

# ── Stage 1: build or fetch elite_cs_sdk wheel ────────────────────────────────
FROM ${ROS_BASE_IMAGE} AS sdk-builder

ARG PYPI_MIRROR=https://pypi.org/simple/
ARG UBUNTU_APT_MIRROR=
# Optional prebuilt wheel URL (e.g. hosted on COS). When set, skips C++ compilation.
ARG ELITE_CS_SDK_WHEEL_URL=
ARG ELITE_CS_SDK_WHEEL_SHA256=
# Pinned official source tarballs (Gitee official mirror first for domestic CI,
# GitHub official tag archive as fallback; both share identical SHA-256).
# Can also be overridden with COS URLs once uploaded.
ARG ELITE_CS_SDK_URL=https://gitee.com/Elite-Robots/Elite_Robots_CS_SDK/repository/archive/1.4.7.tar.gz
ARG ELITE_CS_SDK_FALLBACK_URL=https://github.com/Elite-Robots/Elite_Robots_CS_SDK/archive/refs/tags/1.4.7.tar.gz
ARG ELITE_CS_SDK_SHA256=3ff1fe1abca404e7eb257e058c66850c17f75cf730d3805668eed376573813b1
ARG ELITE_CS_SDK_PY_URL=https://gitee.com/Elite-Robots/Elite_Robots_CS_SDK_Python/repository/archive/1.0.0.tar.gz
ARG ELITE_CS_SDK_PY_FALLBACK_URL=https://github.com/Elite-Robots/Elite_Robots_CS_SDK_Python/archive/refs/tags/1.0.0.tar.gz
ARG ELITE_CS_SDK_PY_SHA256=ef90cf839761bbf2e5dc38d0e751bfe509a7a6008150872ab3b9489e652f3d09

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
            build-essential cmake curl ca-certificates python3-dev python3-pip \
            libboost-dev && \
        rm -rf /var/lib/apt/lists/*; \
        python3 -m pip install --no-cache-dir -i "${PYPI_MIRROR}" \
            setuptools wheel build pybind11 pybind11-stubgen; \
        mkdir -p /tmp/elite_src/sdk /tmp/elite_src/sdk_py; \
        (curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${ELITE_CS_SDK_URL}" -o /tmp/elite_src/sdk.tar.gz \
            || curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${ELITE_CS_SDK_FALLBACK_URL}" -o /tmp/elite_src/sdk.tar.gz); \
        echo "${ELITE_CS_SDK_SHA256}  /tmp/elite_src/sdk.tar.gz" | sha256sum -c -; \
        (curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${ELITE_CS_SDK_PY_URL}" -o /tmp/elite_src/sdk_py.tar.gz \
            || curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${ELITE_CS_SDK_PY_FALLBACK_URL}" -o /tmp/elite_src/sdk_py.tar.gz); \
        echo "${ELITE_CS_SDK_PY_SHA256}  /tmp/elite_src/sdk_py.tar.gz" | sha256sum -c -; \
        tar -xzf /tmp/elite_src/sdk.tar.gz --strip-components=1 -C /tmp/elite_src/sdk; \
        tar -xzf /tmp/elite_src/sdk_py.tar.gz --strip-components=1 -C /tmp/elite_src/sdk_py; \
        python3 -c 'import pathlib; p = pathlib.Path("/tmp/elite_src/sdk_py/src/cpp/CMakeLists.txt"); s = p.read_text(); old = "FetchContent_Declare(\n  pybind11\n  GIT_REPOSITORY ${PYBIND11_REPO}\n  GIT_TAG stable\n)\nFetchContent_MakeAvailable(pybind11)"; assert old in s, "pybind11 FetchContent block not found"; p.write_text(s.replace(old, "find_package(pybind11 CONFIG REQUIRED)", 1))'; \
        PYBIND11_CMAKE_DIR="$(python3 -m pybind11 --cmakedir)"; \
        cmake -S /tmp/elite_src/sdk_py -B /tmp/elite_src/sdk_py/build \
            -DCMAKE_BUILD_TYPE=Release \
            -DELITE_CS_SDK_REPO=/tmp/elite_src/sdk \
            -DELITE_COMPILE_KIN_PLUGIN=OFF \
            -DELITE_COMPILE_POSE_ALG_PLUGIN=OFF \
            -Dpybind11_DIR="${PYBIND11_CMAKE_DIR}" \
            -DPython3_EXECUTABLE="$(which python3)"; \
        cmake --build /tmp/elite_src/sdk_py/build --parallel "$(nproc)" --target python_wheel; \
        cp /tmp/elite_src/sdk_py/dist/elite_cs_sdk-*.whl /tmp/wheels/; \
        rm -rf /tmp/elite_src; \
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
