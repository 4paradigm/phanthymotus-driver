# Explicit engineering-only image, built from a compatible runtime image.
# Context is repository root. No new dependencies, apt, or guessed ROS messages.
ARG A3_RUNTIME_IMAGE
FROM ${A3_RUNTIME_IMAGE}
COPY agibot/A3/teleop_*.py /work/agibot/A3/
COPY agibot/A3/resource/a3_ultra_t3d0_arms.urdf /work/agibot/A3/resource/a3_ultra_t3d0_arms.urdf
COPY agibot/A3/engineering/run_behavior.sh /work/agibot/A3/engineering/run_behavior.sh
RUN /bin/bash -c 'set -e; source /opt/ros/humble/setup.bash; source /tmp/a3_ws/install/setup.bash; python3 -m agibot.A3.teleop_selfcheck --image'
ENTRYPOINT ["/bin/bash", "/work/agibot/A3/engineering/run_behavior.sh"]
CMD ["--help"]
