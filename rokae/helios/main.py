"""Single-domain ROS publisher + loopback MCP server; no vendor DDS participant."""

from common import logsafe

logsafe.install()

import os
import signal
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

from common.vendor_runtime import (
    DriverBundle,
    load_config,
    make_handler,
    resolve_namespace,
    start_registration,
)

from .arm_teach import ArmTeach
from .audio import HeliosMic, HeliosSpeaker
from .base_servo import HeliosBaseServo
from .battery import HeliosBattery
from .camera import HeliosCamera
from .camera_capture import CameraSources
from .chassis_move import HeliosChassisMove
from .depth import create_depth_card
from .device import HeliosJoints
from .estop import HeliosEstop
from .imu import HeliosImu
from .joint_controller import InexJointController
from .joint_move import TOOL_NAME, HeliosJointMove
from .odometry import HeliosOdometry, chassis_feedback
from .relative_move import HeliosRelativeMove
from .trajectory_teach import TrajectoryTeach
from .vision_capture import VisionCapture
from .waist import HeliosWaist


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
    cameras = CameraSources(config)
    chassis = chassis_feedback(config)
    arm_control = None
    if os.environ.get("HELIOS_JOINT_MOVE_ENABLED", "1") == "1":
        arm_control = InexJointController(os.environ.get("HELIOS_STATE_URL") or config["state_url"])
    relative_move, base_drive = HeliosRelativeMove(config), HeliosChassisMove(config)
    HeliosRelativeMove.share_base(relative_move, base_drive)  # one card drives the base at a time
    odometry = HeliosOdometry(config, namespace, ros2, client=chassis["speed_feedback"])
    estop = HeliosEstop(config, namespace, ros2)
    base_servo = HeliosBaseServo(config, namespace, ros2, relative_move, odometry)
    plugins = [HeliosJoints(config, namespace, ros2, on_state_url_change=estop.configure_state_url),
               HeliosBattery(config, namespace, ros2, client=chassis["batteries"]),
               HeliosCamera(config, namespace, ros2, cameras=cameras),
               VisionCapture(cameras),
               depth_card,
               HeliosImu(config, namespace, ros2),
               estop,
               odometry,
               relative_move,
               base_drive,
               base_servo,
               HeliosJointMove(config, controller=arm_control),
               # Shares arm_control's controller: one iNex lease holder per process.
               HeliosWaist(config, controller=arm_control),
               ArmTeach(config, motion_gate=motion_gate), TrajectoryTeach(config, motion_gate=motion_gate),
               HeliosMic(config, namespace, ros2),
               HeliosSpeaker(config, ros2)]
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
        motion = "disabled" if arm_control is None else ("native-sdk" if arm_control.native else "websocket")
        if arm_control is not None:
            missing = arm_control.motion_artifacts()
            if missing:
                # Not fatal: a host without the vendor artefacts still serves
                # joints, cameras, depth and odometry.
                print(f"[helios] {TOOL_NAME} unavailable, host artefacts missing: "
                      f"{', '.join(missing)}", flush=True)
        print(f"[helios] MCP listening on 127.0.0.1:{port}; {TOOL_NAME} enabled={arm_control is not None}; "
              f"motion_transport={motion}", flush=True)
        server.serve_forever()
    finally:
        base_servo.begin_shutdown()
        bundle.stop_all()
        depth_card.join()
        executor.shutdown()
        server.server_close()
        rclpy.shutdown(context=context)
    return 0 if base_servo.shutdown_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
