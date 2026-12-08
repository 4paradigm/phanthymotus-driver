# Full Q1 driver release.261207.6b50fa2 provides the prebuilt SDK runtime (see README).
FROM bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/primebot/q1@sha256:aeb33fbf00dbe343f9b662c3dbd47b977f602a958532b0710ea26f2778dc623e
WORKDIR /work
COPY common/ /work/common/
COPY main.py config.yaml image_sources.json sdk_network.py tts.py tts_transport.py tts_worker.py primebot/q1_native_tts/
COPY deploy/service.yml /deploy/service.yml
RUN ip -j -4 route get 127.0.0.1 >/dev/null && \
    /bin/bash -c 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && \
      PYTHONPATH=/work:/work/primebot/q1_native_tts:${PYTHONPATH:-} /usr/bin/python3 -c "from aimdk_msgs.srv import PlayTts, GetVolume, SetVolume; from rclpy.type_support import check_for_type_support; [check_for_type_support(t) for t in (PlayTts, GetVolume, SetVolume)]" && \
      PYTHONPATH=/work:/work/primebot/q1_native_tts:${PYTHONPATH:-} /usr/bin/python3 /work/primebot/q1_native_tts/main.py --offline-check'
ENTRYPOINT []
CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && export PYTHONPATH=/work:/work/primebot/q1_native_tts:${PYTHONPATH:-}; exec /usr/bin/python3 /work/primebot/q1_native_tts/main.py"]
