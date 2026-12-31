# syntax=docker/dockerfile:1
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
# Only the prepared camera directory is copied from this immutable ARM64 image.
ARG HIKROBOT_RUNTIME=bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/dobot/cra:release.261231.8a9b9a3@sha256:6cb00cf90e82c5b0af9fd21d52b7eb80f11833b54c15aa30685aba81c313612c
FROM ${ROS_BASE_IMAGE} AS sdk-builder
ARG PYPI_MIRROR=https://pypi.org/simple/
WORKDIR /build
COPY build-requirements.txt requirements.txt ./
RUN python3 -m pip install --no-cache-dir -i ${PYPI_MIRROR} -r build-requirements.txt \
    && python3 -m pip wheel --no-cache-dir --no-build-isolation -i ${PYPI_MIRROR} -r requirements.txt -w /build/wheels

# Optional mirror build. BuildKit skips this stage for the registry default.
FROM ${ROS_BASE_IMAGE} AS camera-archive
WORKDIR /build
ARG HIKROBOT_SDK_URL
ADD --checksum=sha256:37b17d934ad067c530406b7be69ddce0dc664a4eeb235875dc3ae2db3a31bcf9 ${HIKROBOT_SDK_URL} ./sdk.zip
COPY deploy/build_camera_sdk.py deploy/stage_ext_camera_sdk.py ./
RUN --network=none python3 -B build_camera_sdk.py

FROM ${HIKROBOT_RUNTIME} AS camera-sdk

FROM ${ROS_BASE_IMAGE}
WORKDIR /work
RUN --mount=type=bind,from=sdk-builder,source=/build/wheels,target=/tmp/dobot-wheels \
    python3 -m pip install --no-cache-dir --no-index /tmp/dobot-wheels/*.whl \
    && python3 -c 'from dobot_sdk.protocol.data_types import MyType; assert MyType.itemsize == 1440'
COPY --from=camera-sdk /opt/dobot-camera/ /opt/dobot-camera/
ENV PYTHONPATH=/work:/opt/dobot-camera/python \
    LD_LIBRARY_PATH=/opt/dobot-camera/Mv3dRgbdSDK/lib/aarch64:/opt/dobot-camera/MVS/lib/aarch64 \
    MV3D_RGBD_SDK_PATH=/opt/dobot-camera/Mv3dRgbdSDK \
    MV3D_RGBD_COMMON_RUNENV=/opt/dobot-camera/Mv3dRgbdSDK/lib \
    MVCAM_COMMON_RUNENV=/opt/dobot-camera/MVS/lib
# Fail the image build on a broken binding or a missing transitive USB dependency.
RUN --network=none python3 -B -c 'from Mv3dRgbdImport.Mv3dRgbdApi import Mv3dRgbd; from Mv3dRgbdImport import Mv3dRgbdDefine; import ctypes; ctypes.CDLL("libMvUsb3vTL.so")'
COPY common/ /work/common/
COPY *.py config.yaml driver.yaml /work/dobot/cra/
COPY resource/ /work/dobot/cra/resource/
COPY deploy/service.yml /deploy/service.yml

ENV PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0 \
    ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
EXPOSE 15746
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && python3 /work/dobot/cra/main.py"]
