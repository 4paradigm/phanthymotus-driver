"""Shared container mount for the camera worker and the host Compose overlay."""

import os
from pathlib import Path


RUNTIME = Path("/opt/dobot-camera")


def sdk_environment(root):
    # No controller settings, ROS paths or credentials are needed in the SDK process.
    return {
        "PATH": os.defpath,
        "HOME": "/tmp",
        "LD_LIBRARY_PATH": f"{root}/Mv3dRgbdSDK/lib/aarch64:{root}/MVS/lib/aarch64",
        "MV3D_RGBD_SDK_PATH": f"{root}/Mv3dRgbdSDK",
        "MV3D_RGBD_COMMON_RUNENV": f"{root}/Mv3dRgbdSDK/lib",
        "MVCAM_COMMON_RUNENV": f"{root}/MVS/lib",
    }
