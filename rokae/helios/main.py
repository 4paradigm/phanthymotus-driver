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
from .joint_move import HeliosJointMove, TOOL_NAME
from .joint_controller import InexJointController
from .relative_move import HeliosRelativeMove
from .chassis_move import HeliosChassisMove
from .waist import HeliosWaist
from .audio import HeliosMic, HeliosSpeaker
from .head import HeliosHead


def stop_plugins(bundle, head):
    # Start the head join immediately without delaying cancellation of the
    # other actuators. Keep their original reverse order on the main thread.
    worker, _ = head.begin_shutdown()
    if worker is None:
        bundle.stop_all()
        return
    joiner = threading.Thread(target=DriverBundle([head]).stop_all, name="helios-head-shutdown")
    try:
        joiner.start()
    except RuntimeError:
        # Cancellation has already started. Preserve normal teardown if
        # the process cannot allocate another thread.
        bundle.stop_all()
        return
    try:
        DriverBundle(plugin for plugin in bundle.plugins if plugin is not head).stop_all()
    finally:
        joiner.join()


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
    arm_control = None
    if os.environ.get("HELIOS_JOINT_MOVE_ENABLED", "1") == "1":
        arm_control = InexJointController(os.environ.get("HELIOS_STATE_URL", config["state_url"]))
    relative_move, base_drive = HeliosRelativeMove(config), HeliosChassisMove(config)
    HeliosRelativeMove.share_base(relative_move, base_drive)  # one card drives the base at a time
    head = HeliosHead(config, motion_gate=motion_gate)
    plugins = [HeliosJoints(config, namespace, ros2),
               HeliosBattery(config, namespace, ros2, client=chassis["batteries"]),
               HeliosCamera(config, namespace, ros2),
               depth_card,
               HeliosImu(config, namespace, ros2),
               HeliosOdometry(config, namespace, ros2, client=chassis["speed_feedback"]),
               relative_move,
               base_drive,
               head,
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
        stop_plugins(bundle, head)
        depth_card.join()
        executor.shutdown()
        server.server_close()
        rclpy.shutdown(context=context)


if __name__ == "__main__":
    main()
