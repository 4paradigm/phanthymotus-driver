# Test/CI only: build from the repository root for isolated ROS verification.
# Never publish/deploy this image as a runtime driver; use the component Dockerfile.
# This image has no robot SDK/device access.
ARG ROS_BASE_IMAGE=ros:humble-ros-base
FROM ${ROS_BASE_IMAGE}
WORKDIR /src
COPY common/ /src/common/
COPY unitree/g1/skill_workbench/ /src/unitree/g1/skill_workbench/
COPY lejurobot/kuavo5-w/kuavo_teleop/ /src/lejurobot/kuavo5-w/kuavo_teleop/
COPY lejurobot/kuavo5-w/resource/kuavo5w_model.urdf /src/lejurobot/kuavo5-w/resource/kuavo5w_model.urdf
COPY lejurobot/kuavo5-w/dds-local.xml /src/lejurobot/kuavo5-w/dds-local.xml
COPY lejurobot/kuavo5-w/device.py /src/lejurobot/kuavo5-w/device.py
COPY pico/4ultra/ext_vr/feedback.py /src/pico/4ultra/ext_vr/feedback.py
COPY tests/test_kuavo_teleop.py /src/tests/test_kuavo_teleop.py
COPY tools/validate_kuavo_teleop_ros.py /src/tools/validate_kuavo_teleop_ros.py
ENV PYTHONDONTWRITEBYTECODE=1
ENV PYTHONPATH=/src:/src/lejurobot/kuavo5-w
ENV ROS_LOG_DIR=/tmp/ros-log
CMD ["bash", "-lc", "source /opt/ros/humble/setup.bash && python3 -m unittest discover -s tests -p test_kuavo_teleop.py -v && python3 tools/validate_kuavo_teleop_ros.py"]
