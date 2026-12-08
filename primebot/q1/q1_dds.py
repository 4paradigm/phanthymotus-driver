"""DDS setup shared by the new joints and expression workers."""
import os
from pathlib import Path


def configure_robot_dds():
    from ament_index_python.packages import get_package_share_directory

    profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[key] = os.environ.get("Q1_FASTDDS_PROFILE", str(profile))
