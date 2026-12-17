"""Load the Q1 image's ROS overlays when pytest runs in place of the driver CMD."""
import os
from pathlib import Path
import subprocess
import sys


def _load_image_environment():
    deps = Path("/opt/q1-test-deps")
    if not deps.is_dir():
        return  # Local runs use the developer's sourced environment.
    sys.path.insert(0, str(deps))
    keys = ("PYTHONPATH", "AMENT_PREFIX_PATH", "LD_LIBRARY_PATH", "ROS_DISTRO", "ROS_VERSION")
    setup = """
        source /opt/ros/humble/setup.bash >&2
        source /ros_ws/install/setup.bash >&2
        source /q1_ws/install/setup.bash >&2
        printenv -0 "$@"
    """
    values = subprocess.check_output(["bash", "-ec", setup, "q1-env", *keys])
    os.environ.update(zip(keys, os.fsdecode(values).split("\0")[:-1], strict=True))
    for path in os.environ["PYTHONPATH"].split(os.pathsep):
        if path and path not in sys.path:
            sys.path.append(path)


_load_image_environment()
