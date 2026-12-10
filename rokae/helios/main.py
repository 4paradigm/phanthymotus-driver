"""Single-domain ROS publisher + loopback MCP server; no vendor DDS participant."""

from common import logsafe

logsafe.install()

import os
import signal
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

from common.vendor_runtime import DriverBundle, load_config, make_handler, resolve_namespace, start_registration
from .arm_teach import ArmTeach
from .trajectory_teach import TrajectoryTeach
from .device import HeliosJoints
from .battery import HeliosBattery
from .camera import HeliosCamera
from .depth import create_depth_card
from .imu import HeliosImu
from .odometry import HeliosOdometry, chassis_feedback
from .relative_move import HeliosRelativeMove


def main():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    config = load_config(__file__)
    context = Context()
    rclpy.init(context=context, domain_id=int(os.environ.get("ROS_DOMAIN_ID", "42")))
    executor = SingleThreadedExecutor(context=context)
    ros2 = SimpleNamespace(ctx_core=context, executor_core=executor)
    motion_gate = threading.Lock()
    namespace = resolve_namespace(config)
    depth_card = create_depth_card(config, ros2, namespace)
    chassis = chassis_feedback(config)
    plugins = [HeliosJoints(config, namespace, ros2),
               HeliosBattery(config, namespace, ros2, client=chassis["batteries"]),
               HeliosCamera(config, namespace, ros2),
               depth_card,
               HeliosImu(config, namespace, ros2),
               HeliosOdometry(config, namespace, ros2, client=chassis["speed_feedback"]),
               HeliosRelativeMove(config),
               ArmTeach(config, motion_gate=motion_gate), TrajectoryTeach(config, motion_gate=motion_gate)]
    bundle = DriverBundle(plugins)
    port = int(config["mcp_port"])
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(lambda: bundle, "rokae-helios", "rokae-helios-driver"))
    stopping = threading.Event()

    def shutdown(_signum, _frame):
        if not stopping.is_set():
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        for plugin in plugins:
            plugin.start()  # Fail startup if model or DDS initialization fails.
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        start_registration(port, config, "rokae-helios-driver")
        print(f"[helios] joints/battery/camera/depth/imu/odometry/relative-move/point2point_teach/trajectory_teach MCP listening on 127.0.0.1:{port}", flush=True)
        server.serve_forever()
    finally:
        bundle.stop_all()
        depth_card.join()
        executor.shutdown()
        server.server_close()
        rclpy.shutdown(context=context)


if __name__ == "__main__":
    main()
