# PiPER ARM64 release.261210.19daebd includes the SDK, motion primitives and URDF.
FROM bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/agilex/piper@sha256:d2eed6ac99e8cdb4fd53c9a28e7ce667920f35948a4ce562f06a24ef54ac101a
WORKDIR /work
COPY common/ /work/common/
COPY main.py hardware.py config.yaml driver.yaml /work/agilex/piper_dual/
COPY world/ /work/agilex/piper_dual/world/
COPY deploy/ /deploy/
EXPOSE 15752
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m agilex.piper_dual.main"]
