"""Image/offline numerical smoke check. Never instantiates ROS nodes or cards."""
import argparse
import json
import platform
import sys

from .teleop_kinematics import A3Kinematics, WAIST_NAMES
from .teleop_worker import A3NumericalWorker


def _check_media():
    """Exercise the driver's NumPy paths against ROS messages without a node."""
    import numpy as np
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from .cameras import DEPTH_CONTRACT, depth_to_contract
    from .spatial_cloud import MapCloudProjector

    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="lidar"),
                                           [[1., 2., 3.], [float("nan"), 0., 0.]])
    restored = deserialize_message(serialize_message(cloud), PointCloud2)
    if next(iter(point_cloud2.read_points(restored)))["x"] != 1.:
        raise RuntimeError("a3_ros_xyz_read_failed")
    np.testing.assert_array_equal(MapCloudProjector._lidar(restored), [[1., 2., 3.]])
    depth = np.array([[1000, 1500], [2000, 0]], dtype=np.uint16)
    resized = depth_to_contract(depth)
    if resized.shape != DEPTH_CONTRACT[::-1]:
        raise RuntimeError("a3_depth_resize_failed")
    np.testing.assert_array_equal(resized[[0, -1]][:, [0, -1]], depth)


def check_driver():
    """Check the ROS interpreter and the real coordinator launch path separately."""
    import subprocess
    import numpy
    from .teleop_process import coordinator_command

    if sys.prefix != sys.base_prefix or numpy.__version__ != "1.21.5":
        raise RuntimeError("a3_driver_numerical_environment_changed")
    _check_media()
    # Start no coordinator, ROS node or robot connection during the build.
    command = coordinator_command()
    result = subprocess.check_output([command[0], "-c",
        "import numpy, pinocchio; print(numpy.__version__, pinocchio.__version__)"],
        text=True, timeout=30).strip()
    if result != "2.2.6 3.4.0":
        raise RuntimeError("a3_coordinator_numerical_environment_changed")
    return {"driver_numpy": numpy.__version__, "coordinator": result}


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
        from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
        from std_msgs.msg import String, UInt8MultiArray
        message = JointState()
        message.name, message.position = ["check"], [0.]
        if deserialize_message(serialize_message(message), JointState).name != ["check"]:
            raise RuntimeError("a3_ros_serialization_failed")
        camera = CameraInfo()
        camera.k[:] = numpy.arange(9, dtype=numpy.float64)
        restored = deserialize_message(serialize_message(camera), CameraInfo)
        if not numpy.array_equal(restored.k, camera.k):
            raise RuntimeError("a3_camera_matrix_serialization_failed")
        for cls in (CompressedImage, UInt8MultiArray):
            payload = cls()
            payload.data = [0, 127, 255]
            if bytes(deserialize_message(serialize_message(payload), cls).data) != bytes(payload.data):
                raise RuntimeError("a3_ros_payload_serialization_failed:" + cls.__name__)
        assert String is not None and rclpy is not None
        _check_media()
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--image", action="store_true", help="Require ARM64 Linux/Python 3.10 and ROS imports")
    mode.add_argument("--driver", action="store_true", help="Check the stock ROS interpreter")
    args = parser.parse_args()
    print(json.dumps(check_driver() if args.driver else check(image=args.image), indent=2))
