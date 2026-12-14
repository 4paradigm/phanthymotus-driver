ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE} AS ros-base
# Use a public mirror; the base image's Tencent mirror requires VPC DNS.
ARG APT_MIRROR=http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports
ARG ROS_APT_MIRROR=http://packages.ros.org/ros2/ubuntu

# Some ros-base images remove the source link while retaining ros2-apt-source.
# Restore its signed repository configuration for both build and runtime stages.
RUN if [ ! -e /etc/apt/sources.list.d/ros2.sources ] \
        && [ -f /usr/share/ros-apt-source/ros2.sources ]; then \
        ln -s /usr/share/ros-apt-source/ros2.sources /etc/apt/sources.list.d/ros2.sources; \
    fi \
    && sed -i -e "s|http://mirrors.tencentyun.com/ubuntu-ports|${APT_MIRROR}|g" \
        -e "s|http://ports.ubuntu.com/ubuntu-ports|${APT_MIRROR}|g" /etc/apt/sources.list \
    && find -L /etc/apt/sources.list.d -type f -exec sed -i \
        -e "s|http://packages.ros.org/ros2/ubuntu|${ROS_APT_MIRROR}|g" \
        -e 's/^Types: deb deb-src/Types: deb/' -e '/^deb-src /d' {} +

FROM ros-base AS build-deps
# The robot link uses libfranka TCP/UDP; DDS stays on the fleet loopback profile.
# Pinocchio comes from the ROS repository, whose packages support ARM64.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates python3-yaml ros-humble-rmw-fastrtps-cpp \
        ros-humble-pinocchio libpocofoundation80 libpoconet80 libfmt8 \
        libtinyxml2-9 libconsole-bridge1.0 \
    && rm -rf /var/lib/apt/lists/*

FROM build-deps AS builder

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential cmake pkg-config patch curl libpoco-dev libeigen3-dev libfmt-dev \
        libtinyxml2-dev libconsole-bridge-dev \
    && rm -rf /var/lib/apt/lists/*

# libfranka 0.18.1 uses FCI protocol 10 (robot system >= 5.9.0).
# Fetch pinned official sources from COS; verify before extracting or patching.
# See vendor/SOURCE.md for upstream revisions and archive provenance.
ARG LIBFRANKA_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/franka/libfranka-0.18.1.tar.gz
ARG LIBFRANKA_COMMON_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/franka/libfranka-0.18.1-common.tar.gz
COPY cmake/ /tmp/franka-cmake/
RUN mkdir -p /tmp/franka-source /tmp/libfranka/common \
    && curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${LIBFRANKA_URL}" -o /tmp/franka-source/libfranka.tar.gz \
    && curl -fsSL --retry 3 --connect-timeout 20 --max-time 180 "${LIBFRANKA_COMMON_URL}" -o /tmp/franka-source/common.tar.gz \
    && echo "b682dbb2c6c564608b7b3ec443f332545dde94dee6969237f182441f21c23951  /tmp/franka-source/libfranka.tar.gz" | sha256sum -c - \
    && echo "75f26fc8794e4ae149086b59dda9de9d61cba845c375a51d13dd886ba7a9c104  /tmp/franka-source/common.tar.gz" | sha256sum -c - \
    && tar -xzf /tmp/franka-source/libfranka.tar.gz --strip-components=1 -C /tmp/libfranka \
    && tar -xzf /tmp/franka-source/common.tar.gz --strip-components=1 -C /tmp/libfranka/common \
    && patch --batch --forward --fuzz=0 -d /tmp/libfranka -p1 < /tmp/franka-cmake/libfranka-offline-version.patch \
    && rm -rf /tmp/franka-source

RUN /bin/bash -c 'source /opt/ros/humble/setup.bash \
    && cmake -S /tmp/libfranka -B /tmp/libfranka/build \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DCMAKE_MODULE_PATH=/tmp/franka-cmake \
        -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_DOCUMENTATION=OFF -DGENERATE_PYLIBFRANKA=OFF \
    && cmake --build /tmp/libfranka/build --parallel 2 \
    && cmake --install /tmp/libfranka/build'

COPY native/ /tmp/franka-native/
RUN /bin/bash -c 'source /opt/ros/humble/setup.bash \
    && cmake -S /tmp/franka-native -B /tmp/franka-native/build \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/franka-native/build --parallel 2 \
    && ctest --test-dir /tmp/franka-native/build --output-on-failure \
    && cmake --install /tmp/franka-native/build'

# Fetch separately from the source tree. Mirrors must serve identical bytes.
FROM build-deps AS garment-model
ARG GARMENT_MODEL_URL=https://huggingface.co/Bingsu/adetailer/resolve/53cc19de382014514d9d4038601d261a7faa9b7b/deepfashion2_yolov8s-seg.pt
RUN apt-get update && apt-get install -y --no-install-recommends curl && curl -fsSL --retry 3 --connect-timeout 20 --max-time 240 "$GARMENT_MODEL_URL" -o /tmp/shirt.pt \
    && echo "c319c15e86443ea61f70b40620909d737c47ff2a39381536503ac5c54772f8ac  /tmp/shirt.pt" | sha256sum -c -

FROM ros-base

# ros-humble-pinocchio depends on all Boost development packages, MPI and a
# Fortran compiler. Keep that SDK build environment out of the final image.
# These runtime packages and five ROS library families were checked with ldd
# against the ARM64 reader; apt resolves the Ubuntu libraries' dependencies.
# libfranka needs TinyXML2 (libtinyxml2-9); urdfdom also needs the separate
# original TinyXML library (libtinyxml2.6.2v5). Both are available in Jammy.
# iproute2 and aiohttp support bounded, read-only Desk device discovery.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates python3-yaml python3-aiohttp python3-scipy iproute2 openssh-client sshpass ros-humble-rmw-fastrtps-cpp \
        libpocofoundation80 libpoconet80 libfmt8 libtinyxml2-9 libconsole-bridge1.0 \
        libboost-filesystem1.74.0 libboost-serialization1.74.0 \
        libassimp5 liboctomap1.9 libtinyxml2.6.2v5 libusb-1.0-0 python3-pip \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /usr/local/lib/libfranka.so.0.18.1 /usr/local/lib/
COPY --from=builder /opt/ros/humble/lib/*/libpinocchio_default.so.* \
    /opt/ros/humble/lib/*/libpinocchio_parsers.so.* \
    /opt/ros/humble/lib/*/libcoal.so.* \
    /opt/ros/humble/lib/*/liburdfdom_model.so.* \
    /opt/ros/humble/lib/*/liburdfdom_world.so.* /usr/local/lib/
COPY --from=builder /usr/local/bin/franka-state-reader /usr/local/bin/franka-gripper /usr/local/bin/
COPY --from=builder /tmp/libfranka/LICENSE /tmp/libfranka/NOTICE /usr/share/licenses/libfranka/
COPY --from=builder /tmp/libfranka/common/LICENSE /tmp/libfranka/common/NOTICE /usr/share/licenses/libfranka-common/
COPY --from=builder /usr/share/doc/ros-humble-pinocchio/copyright /usr/share/licenses/pinocchio/copyright
COPY --from=builder /usr/share/doc/ros-humble-coal/copyright /usr/share/licenses/coal/copyright
COPY --from=builder /usr/share/doc/ros-humble-urdfdom/copyright /usr/share/licenses/urdfdom/copyright
# Resolve copied SDK libraries without running ldconfig under QEMU.
# Keep the no-argument smoke check: it loads all libraries and must exit 2.
ENV LD_LIBRARY_PATH=/usr/local/lib
RUN ln -s libfranka.so.0.18.1 /usr/local/lib/libfranka.so.0.18 \
    && (/usr/local/bin/franka-state-reader; test "$?" -eq 2)

WORKDIR /work
COPY common/ /work/common/
COPY main.py device.py joint_monitor.py arm_ips.py arm_ip_sync.py hardware.py pnp_remote_teleop.py pnp_initialize.py pnp_install_remote.py pnp_discovery.py gripper.py gripper_hardware.py discovery.py camera.py camera_backend.py realsense.py camera_contract.py config.yaml driver.yaml requirements.txt /work/franka/fr3/
ARG PYPI_MIRROR=https://pypi.org/simple/
RUN python3 -m pip install --no-cache-dir --only-binary=:all: -i ${PYPI_MIRROR} \
    numpy==1.23.5 opencv-python-headless==4.11.0.86 pyrealsense2==2.56.5.9235
# Keep the existing headless OpenCV package. Avoid the GUI wheel pulled by YOLO.
RUN python3 -m pip install --no-cache-dir --only-binary=:all: --index-url https://download.pytorch.org/whl/cpu torch==2.6.0 torchvision==0.21.0 --extra-index-url "${PYPI_MIRROR}" \
    && python3 -m pip install --no-cache-dir --only-binary=:all: -i "${PYPI_MIRROR}" numpy==1.23.5 torch==2.6.0 matplotlib pillow requests psutil polars nvidia-ml-py "ultralytics-thop>=2.2.4" \
    && python3 -m pip install --no-cache-dir --no-deps -i "${PYPI_MIRROR}" ultralytics==8.4.234
COPY --from=garment-model /tmp/shirt.pt /opt/models/deepfashion2_yolov8s-seg.pt
COPY garment_detection.py garment_plugin.py /work/franka/fr3/
RUN PYTHONPATH=/work python3 -c "from franka.fr3.garment_plugin import GarmentPlugin; from franka.fr3.garment_detection import GarmentDetector; GarmentDetector('/opt/models/deepfashion2_yolov8s-seg.pt')"
COPY resource/ /work/franka/fr3/resource/
COPY pick_place/ /work/franka/fr3/pick_place/
COPY deploy/ /deploy/

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_LOCALHOST_ONLY=0 \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=0 \
    PYTHONPATH=/work

EXPOSE 15723
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 /work/franka/fr3/main.py"]
