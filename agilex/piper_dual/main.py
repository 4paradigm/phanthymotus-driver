"""PiPER pair on two CAN buses, with one actuator and four passive sensors."""

from agilex.piper_shared.camera_live import PiperCameraLive
from agilex.piper_shared.intent_monitor import add_intent_monitor
from common.vendor_runtime import run_driver

from .hardware import StationArm
from .world import WorldCard, geo


class ArmSensors:
    def __init__(self, side, runtime, ros):
        self.runtime = runtime
        self.joints = add_intent_monitor([runtime], runtime.config, ros, joints_card=True)[1]
        self.camera = PiperCameraLive(runtime, ros)
        self.camera.sensor_card = True
        self.camera.NAME = f"{side}_camera"
        self.camera.TITLE = f"{side.title()} wrist camera"
        self.side = side

    def get_tools(self):
        joints = self.joints.get_tools()[0]
        joints.update(name=f"{self.side}_joints", title=f"{self.side.title()} Joints")
        return [joints, *self.camera.get_tools()]

    def start(self):
        self.joints.start()
        self.camera.start()

    def dispatch(self, action, args):
        name = args.get("_tool_name", action)
        sensor = self.camera if name == self.camera.NAME else self.joints
        if action in (self.camera.NAME, f"{self.side}_joints"):
            action = "info"
        return sensor.dispatch(action, args)

    def stop(self):
        try:
            self.camera.stop()
            self.joints.stop()
        finally:
            self.runtime.stop()


def build_plugins(config, namespace, ros):
    arms = config["arms"]
    for key in ("can_interface", "ros_namespace", "data_dir"):
        if arms["left"][key] == arms["right"][key]:
            raise ValueError(f"Each PiPER needs a distinct {key}")
    if arms["left"]["camera"]["device"] == arms["right"]["camera"]["device"]:
        raise ValueError("Select two different wrist cameras")
    hardware = {}
    sensors = []
    for side in geo.ARMS:
        cfg = {
            **arms[side],
            "joint_limits_deg": config["joint_limits_deg"],
            "gripper_limits_mm": config["gripper_limits_mm"],
        }
        arm = StationArm(cfg, cfg["ros_namespace"], ros)
        sensor = ArmSensors(side, arm, ros)
        for tool, source in zip(sensor.get_tools(), (side + "_joints", side)):
            if tool["topic_out"][0]["topic"] != config["sources"][source]:
                raise ValueError(f"{source}: source must match the local sensor topic")
        hardware[side] = arm
        sensors.append(sensor)
    return [*sensors, WorldCard(config, namespace, ros, hardware)]


if __name__ == "__main__":
    run_driver(
        __file__,
        "agilex-piper-dual-system-driver",
        "agilex-piper-dual-system",
        build_plugins,
        listen_host="127.0.0.1",
    )
