"""Read-only Traditional MPC status and exclusive driver profile for Standing."""
from __future__ import annotations


def standing_profile(config):
    backend = config.get("plugins", {}).get("head_servo", {}).get("backend", "lowcmd")
    if backend not in ("lowcmd", "developer_lowcmd", "standing", "standing_mpc"):
        raise ValueError(f"Unknown head_servo.backend={backend!r}, expected developer_lowcmd or standing_mpc")
    arm = config.get("plugins", {}).get("arm", {}).get("backend", "developer_lowcmd")
    if arm not in ("developer_lowcmd", "standing_mpc"):
        raise ValueError(f"Unknown arm.backend={arm!r}")
    standing = arm == "standing_mpc" or backend in ("standing", "standing_mpc")
    if standing and config.get("variant") != "pro":
        raise ValueError("Standing requires Adam Pro (SPPRO)")
    return standing


def _replies():
    # The bundled legacy proto has an incompatible int32 mode at field 3.
    # Isolate the two installed MPC response subsets from that descriptor pool.
    from google.protobuf import descriptor_pb2 as pb, descriptor_pool, message_factory
    file = pb.FileDescriptorProto(name="adam_standing_status.proto", syntax="proto3")
    f = pb.FieldDescriptorProto
    for name, fields in (
        ("Control", [(3, "domain_id", f.TYPE_INT32)]),
        ("Robot", [(3, "fsm_name", f.TYPE_STRING), (4, "current_motion", f.TYPE_STRING),
                   (5, "current_action_list", f.TYPE_STRING), (20, "current_control_mode", f.TYPE_INT32)]),
    ):
        msg = file.message_type.add(name=name)
        for number, field, kind in [(1, "success", f.TYPE_BOOL), (2, "message", f.TYPE_STRING), *fields]:
            msg.field.add(name=field, number=number, type=kind,
                          label=f.LABEL_REPEATED if field == "current_action_list" else f.LABEL_OPTIONAL)
    types = descriptor_pool.DescriptorPool().Add(file).message_types_by_name
    return tuple(message_factory.GetMessageClass(types[k]) for k in ("Control", "Robot"))


class StandingStatus:
    """Only two getters, called from the existing PAC poll, never on the servo timer."""

    def __init__(self, host):
        import grpc
        control, robot = _replies()
        self.channel = grpc.insecure_channel(f"{host}:6666", options=(
            ("grpc.enable_http_proxy", 0), ("grpc.enable_retries", 0)))
        self.control = self.channel.unary_unary(
            "/adam_control.RobotControl/GetControlState", response_deserializer=control.FromString)
        self.robot = self.channel.unary_unary(
            "/adam_control.RobotControl/GetRobotState", response_deserializer=robot.FromString)

    def get_robot_state(self):
        ctrl = self.control(b"", timeout=0.5)
        # GetRobotStateRequest.get_state_flag = true (protobuf field 1).
        robot = self.robot(b"\x08\x01", timeout=0.5)
        ready = (ctrl.success and ctrl.message == "Traditional" and ctrl.domain_id == 0
                 and robot.success and robot.current_control_mode == 0 and robot.fsm_name == "Stand"
                 and not robot.current_motion and not robot.current_action_list)
        return dict(success=ctrl.success and robot.success, fsm_state=robot.fsm_name,
                    standing_ready=ready, standing_reason="" if ready else
                    f"MPC requires Traditional/Stand without other actions, got {ctrl.message!r} "
                    f"domain={ctrl.domain_id}, mode={robot.current_control_mode}, FSM={robot.fsm_name!r}, "
                    f"motion={robot.current_motion!r}, actions={list(robot.current_action_list)}")

    def close(self):
        self.channel.close()
