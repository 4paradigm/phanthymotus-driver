"""Image/offline numerical smoke check. Never instantiates ROS nodes or cards."""
import argparse
import json
import platform
import sys

from .teleop_kinematics import A3Kinematics, WAIST_NAMES
from .teleop_worker import A3NumericalWorker


def check(*, image=False):
    import numpy
    import pinocchio
    if image:
        if sys.platform != "linux" or platform.machine() != "aarch64":
            raise RuntimeError("a3_image_requires_linux_arm64")
        if sys.version_info[:2] != (3, 10):
            raise RuntimeError("a3_image_requires_cpython310_revalidate_base_image")
        if numpy.__version__ != "2.2.6" or pinocchio.__version__ != "3.4.0":
            raise RuntimeError("a3_image_numerical_version_mismatch")
        # Exercise the installed ROS type support without nodes, discovery or publishers.
        import rclpy
        from rclpy.serialization import serialize_message, deserialize_message
        from sensor_msgs.msg import CameraInfo, CompressedImage, JointState, PointCloud2
        from std_msgs.msg import String
        message = JointState()
        message.name, message.position = ["check"], [0.]
        if deserialize_message(serialize_message(message), JointState).name != ["check"]:
            raise RuntimeError("a3_ros_serialization_failed")
        camera = CameraInfo()
        camera.k[:] = numpy.arange(9, dtype=numpy.float64)
        restored = deserialize_message(serialize_message(camera), CameraInfo)
        if not numpy.array_equal(restored.k, camera.k):
            raise RuntimeError("a3_camera_matrix_serialization_failed")
        for cls in (CompressedImage, PointCloud2):
            payload = cls()
            payload.data = [0, 127, 255]
            if bytes(deserialize_message(serialize_message(payload), cls).data) != bytes(payload.data):
                raise RuntimeError("a3_ros_payload_serialization_failed:" + cls.__name__)
        assert String is not None and rclpy is not None
    seed = [-.25, .3, .15, .5, .1, -.2, .1, -.25, -.3, -.15, .5, -.1, -.2, -.1]
    waist = dict.fromkeys(WAIST_NAMES, 0.)
    kinematics = A3Kinematics()
    targets = kinematics.forward(seed, waist=waist)
    worker = A3NumericalWorker()
    process = worker._process
    try:
        result = worker.solve(targets, seed, waist=waist,
                              timeout_ns=300_000_000, identity={"purpose": "image_selfcheck"})
        if not result.accepted:
            raise RuntimeError("a3_selfcheck_ik_rejected: " + result.reason)
    finally:
        worker.close()
    if process.poll() is None:
        raise RuntimeError("a3_selfcheck_child_not_reaped")
    return {"selfcheck": "passed", "platform": sys.platform, "architecture": platform.machine(),
            "python": platform.python_version(), "numpy": numpy.__version__,
            "pinocchio": pinocchio.__version__, "model_sha256": kinematics.descriptor()["model_sha256"],
            "joint_count": len(result.joints), "child_reaped": True,
            "model_variant": kinematics.descriptor()["variant"],
            "source_model_sha256": kinematics.descriptor()["source_model_sha256"],
            "ros_import_checked": image, "robot_connected": False, "output_active": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", action="store_true", help="Require ARM64 Linux/Python 3.10 and ROS imports")
    print(json.dumps(check(image=parser.parse_args().image), indent=2))
