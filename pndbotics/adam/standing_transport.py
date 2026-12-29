"""PNDbotics upper-body ROS 2 transport and read-only traditional MPC status."""

import os
import threading
import time


RECEIVER = "/adam_joint_state_subscriber"
SOURCE = "/adam_joint_state_publisher"
COMMAND = "/joint_states"
FEEDBACK = "/robot_states"
JOINT_TYPE = "sensor_msgs/msg/JointState"
PERIOD = 0.01  # pnd_adam_ros2_publish publishes at 100 Hz.


def _mpc_messages():
    """Read-only wire projection of pnd_grpc mpc_client v1.4.0.

    The legacy adam_control_pb2 shipped here uses different field types/numbers.
    Use a private descriptor pool so it cannot shadow the controller's schema.
    """
    from google.protobuf import descriptor_pb2 as desc, descriptor_pool, message_factory

    file = desc.FileDescriptorProto(name="mpc_status.proto", package="adam_control", syntax="proto3")
    field = desc.FieldDescriptorProto
    for name, fields in {
        "GetControlStateResponse": [(3, "domain_id", field.TYPE_INT32)],
        "GetRobotStateResponse": [
            (3, "fsm_name", field.TYPE_STRING), (4, "current_motion", field.TYPE_STRING),
            (5, "current_action_list", field.TYPE_STRING),
            (15, "x_vel", field.TYPE_DOUBLE), (16, "y_vel", field.TYPE_DOUBLE),
            (17, "yaw_vel", field.TYPE_DOUBLE), (18, "balance_control_state", field.TYPE_BOOL),
            (20, "current_control_mode", field.TYPE_INT32),
        ],
    }.items():
        message = file.message_type.add(name=name)
        for number, key, kind in [(1, "success", field.TYPE_BOOL), (2, "message", field.TYPE_STRING), *fields]:
            message.field.add(name=key, number=number, type=kind,
                              label=field.LABEL_REPEATED if key == "current_action_list" else field.LABEL_OPTIONAL)
    pool = descriptor_pool.DescriptorPool()
    pool.Add(file)
    return tuple(message_factory.GetMessageClass(pool.FindMessageTypeByName("adam_control." + name))
                 for name in ("GetControlStateResponse", "GetRobotStateResponse"))


class MpcStatus:
    """Status only. No mode switching and no reuse of Motus's RL/PAC address."""

    def __init__(self, channel):
        control, robot = _mpc_messages()
        self.channel = channel
        self.control = channel.unary_unary("/adam_control.RobotControl/GetControlState",
                                          response_deserializer=control.FromString)
        self.robot = channel.unary_unary("/adam_control.RobotControl/GetRobotState",
                                        response_deserializer=robot.FromString)

    def standing(self):
        # Both official Python client queries use default (empty) requests.
        control = self.control(b"", timeout=0.08)
        if (not control.success or control.domain_id != 0
                or control.message.strip().lower() != "traditional"):
            return False
        robot = self.robot(b"", timeout=0.08)
        return (robot.success and not robot.balance_control_state and robot.current_control_mode == 0
                and robot.fsm_name == "Stand"
                and not robot.current_motion and not robot.current_action_list
                and all(v == 0 for v in (robot.x_vel, robot.y_vel, robot.yaw_vel)))


def valid_domain(domain):
    # Never join the Motus graph for upper-body commands.
    return type(domain) is int and 0 <= domain <= 232 and domain != 42


class StandingTransport:
    """Separate, explicitly scoped ROS context. Inherit the host's network isolation."""

    def __init__(self, domain):
        if not valid_domain(domain):
            raise ValueError("a verified upper-body ROS domain distinct from Motus is required")
        self.domain = domain
        self.node = self.context = self.executor = self.writer = self.mpc = None
        self._stop = threading.Event()
        self._threads = []

    def start(self, card):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            raise RuntimeError("standing ROS requires the vendor host-local launch environment")
        import grpc
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState

        self._stop.clear()
        self.context = Context()
        self.context.init(args=[], initialize_logging=False, domain_id=self.domain)
        if self.context.get_domain_id() != self.domain:
            raise RuntimeError("upper-body domain mismatch")
        self.node = Node("adam_standing_elbow", context=self.context,
                         use_global_arguments=False, start_parameter_services=False, enable_rosout=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.message = JointState
        self.node.create_subscription(JointState, FEEDBACK, card.observe, qos_profile_sensor_data)
        self.node.create_timer(PERIOD, card.tick)
        if card.enabled:
            # The reference launchers are host-local. No connection to the
            # Jetson's configured RL server, PAC or any public endpoint.
            self.mpc = MpcStatus(grpc.insecure_channel("127.0.0.1:6666", options=(
                ("grpc.enable_http_proxy", 0), ("grpc.enable_retries", 0))))
            self._launch(self._poll_mode, card)
        self._launch(self._spin, card)

    def _launch(self, target, card):
        thread = threading.Thread(target=target, args=(card,), daemon=True)
        self._threads.append(thread)
        thread.start()

    def _spin(self, card):
        try:
            while not self._stop.is_set():
                self.executor.spin_once(timeout_sec=0.05)
        except Exception:
            card.disconnected()

    def _poll_mode(self, card):
        # Never block the 100 Hz timer on a network request.
        while not self._stop.is_set():
            at = time.monotonic()
            try:
                ok = self.mpc.standing()
            except Exception:
                ok = False
            card.mode_sample(ok, at)
            self._stop.wait(0.05)

    def now_ns(self):
        return self.node.get_clock().now().nanoseconds

    @staticmethod
    def _node_name(endpoint):
        return endpoint.node_namespace.rstrip("/") + "/" + endpoint.node_name

    def source_ok(self):
        sources = self.node.get_publishers_info_by_topic(FEEDBACK)
        return (len(sources) == 1 and sources[0].topic_type == JOINT_TYPE
                and self._node_name(sources[0]) == SOURCE)

    def command_state(self):
        receivers = self.node.get_subscriptions_info_by_topic(COMMAND)
        if (len(receivers) != 1 or receivers[0].topic_type != JOINT_TYPE
                or self._node_name(receivers[0]) != RECEIVER):
            return "interlocks_unverified"
        writers = self.node.get_publishers_info_by_topic(COMMAND)
        if self.writer is None:
            return "resource_busy" if writers else None
        if writers and (len(writers) != 1 or writers[0].topic_type != JOINT_TYPE
                        or self._node_name(writers[0]) != self.node.get_fully_qualified_name()):
            return "resource_busy"
        if not writers or self.writer.get_subscription_count() != 1:
            return "discovering"
        return None

    def release(self):
        if self.writer is not None:
            if not self.node.destroy_publisher(self.writer):
                raise RuntimeError("ROS publisher release failed")
            self.writer = None

    def prepare(self):
        if self.writer is None:
            self.writer = self.node.create_publisher(self.message, COMMAND, 1)

    def publish(self, names, positions):
        msg = self.message()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name, msg.position = list(names), list(positions)
        msg.velocity, msg.effort = [0.0] * len(names), [0.0] * len(names)
        self.writer.publish(msg)  # rclpy returns None. Only feedback confirms arrival.

    def close(self):
        self._stop.set()
        if self.mpc:
            self.mpc.channel.close()
        for thread in self._threads:
            thread.join()
        self._threads.clear()
        if self.executor:
            self.executor.shutdown()
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
        self.node = self.context = self.executor = self.writer = self.mpc = None
