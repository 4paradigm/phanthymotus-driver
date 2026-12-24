"""Shared offline FR3 harness and synchronous chunks: real Servo and ControlSink."""

import copy
import importlib
import json
import math
import sys
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

from common.control import ControlSink, Verdict
from common.vendor_runtime import DriverBundle


CARD = "offline"
INPUT = "/test/fr3/commands"
IP = "192.0.2.3"
Q = (0.11, -0.22, 0.33, -1.44, 0.55, 1.66, -0.77)
STILL = (0.0,) * 7
TERMINAL = {"succeeded", "cancelled", "failed", "rejected"}


class Clock:
    def __init__(self):
        self.ms = 0
        self.wall_ms = 1_780_000_000_000

    def monotonic(self):
        return (10_000 + self.ms + 0.25) / 1000

    def wall(self):
        return (self.wall_ms + 0.25) / 1000

    def advance(self, ms, wall=None):
        self.ms += ms
        self.wall_ms += ms if wall is None else wall


class Node:
    def __init__(self, *args, **kwargs):
        self.frames = {}
        self.subscriptions = {}
        self.qos = {}
        self.timers = []

    def create_publisher(self, _msg_type, topic, _qos):
        self.qos[topic] = _qos
        frames = self.frames.setdefault(topic, [])
        return SimpleNamespace(publish=lambda msg: frames.append(json.loads(msg.data)))

    def create_subscription(self, _msg_type, topic, callback, _qos):
        self.qos[topic] = _qos
        self.subscriptions[topic] = callback
        return callback

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return SimpleNamespace(cancel=lambda: None)

    def destroy_node(self):
        self.subscriptions.clear()
        self.timers.clear()


@pytest.fixture
def ros(monkeypatch):
    qos_value = SimpleNamespace(RELIABLE=1, BEST_EFFORT=2, KEEP_LAST=3, VOLATILE=4, TRANSIENT_LOCAL=5)
    for name, attrs in {
        "rclpy": {},
        "rclpy.node": {"Node": Node},
        "rclpy.qos": {
            "QoSProfile": SimpleNamespace,
            "ReliabilityPolicy": qos_value,
            "HistoryPolicy": qos_value,
            "DurabilityPolicy": qos_value,
        },
        "std_msgs": {},
        "std_msgs.msg": {"String": type("String", (SimpleNamespace,), {})},
    }.items():
        module = ModuleType(name)
        vars(module).update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    return SimpleNamespace(executor_core=Mock())


class Backend:
    """An SDK event/result never changes the independently measured samples."""

    def __init__(self, clock, *, gripper=False):
        self.clock = clock
        self.gripper = gripper
        self.sample = (dict(width=.08, max_width=.08, is_grasped=False, temperature=32) if gripper
                       else dict(q=Q, q_d=Q, dq=STILL, tau_J=STILL, robot_mode=1,
                                 capabilities=["joint_position", "joint_servo"]))
        self.calls = []
        self.records = {}
        self.latest = None
        self.capture()

    def capture(self, **fields):
        ns = int(self.clock.monotonic() * 1e9)
        self.sample.update(connected=True, control_ready=True, state="connected", error=None,
                           timestamp_ms=self.clock.wall_ms, _received_ms=self.clock.ms,
                           **({"sdk_received_ns": ns} if self.gripper else {"captured_ns": ns}))
        self.sample.update(fields)

    def snapshot(self):
        sample = copy.deepcopy(self.sample)
        sample["data_age_ms"] = self.clock.ms - sample.pop("_received_ms")
        return sample

    def record(self, kind, *args, **kwargs):
        self.calls.append((kind, copy.deepcopy(args), copy.deepcopy(kwargs)))
        self.latest = str(len(self.calls))
        self.records[self.latest] = dict(command_id=self.latest, status="submitted", error=None)
        return self.latest

    def move_timed(self, owner, segments, speed_rad_s, tolerance_rad, timeout_s):
        return self.record("TIMED", owner, segments, speed_rad_s, tolerance_rad, timeout_s)

    def start_servo(self, owner, *, max_speed_rad_s, watchdog_s):
        self.servo_owner = owner
        return self.record("SERVO", owner, max_speed_rad_s, watchdog_s)

    def send_servo_target(self, owner, command_id, target_rad):
        assert owner is self.servo_owner and command_id == self.latest
        assert self.motion()["status"] not in TERMINAL | {"stopping"}
        self.calls.append(("TARGET", (owner, command_id, tuple(target_rad)), {}))

    def command(self, owner, action, **parameters):
        assert action in {"set_position", "grasp"}, "Servo must not home the gripper"
        return self.record(action, owner, **parameters)

    def motion(self, command_id=None):
        selected = command_id or self.latest
        if selected is None:
            return {"status": "idle"}
        if selected not in self.records:
            raise ValueError("Unknown motion command_id")
        return self.records[selected].copy()

    def wait(self, command_id, timeout=None):
        assert timeout == 0, "tick must not block on either native motion"
        record = self.motion(command_id)
        if record["status"] not in TERMINAL:
            raise TimeoutError("native motion pending")
        return record

    def finish(self, status="succeeded", **fields):
        self.records[self.latest].update(status=status, **fields)

    def stop_motion(self, owner=None, command_id=None):
        selected = command_id or self.latest
        record = self.records.get(selected)
        if record is None or (command_id is None and record["status"] in TERMINAL):
            return {"status": "idle"}
        if record["status"] not in TERMINAL | {"stopping"}:
            self.calls.append(("STOP", (owner, selected), {}))
            record.update(status="stopping")
        return self.motion(selected)

    def stop_gripper(self, owner):
        record = self.records.get(self.latest)
        if record and record["status"] not in TERMINAL:
            return self.stop_motion(owner, self.latest)
        command_id = self.record("STOP", owner)
        self.records[command_id]["status"] = "stopping"
        return self.motion(command_id)


class OwnedReader(Backend):
    def __init__(self, clock, address, *, gripper):
        super().__init__(clock, gripper=gripper)
        self.address = address
        self.owners = set()
        self.close_deadline = .02
        self.stopping = self.stopped = False

    def register_owner(self, owner):
        self.owners.add(owner)

    def release_owner(self, owner):
        self.owners.remove(owner)

    def close(self):
        self.stopping = self.stopped = True


class Harness:
    def __init__(self, plugin, clock, arm, hand, ros):
        self.plugin, self.clock, self.arm, self.hand, self.ros = plugin, clock, arm, hand, ros

    def call(self, action, **kwargs):
        return self.plugin.call_tool("servo", dict(action=action, instance_id=CARD, **kwargs))

    def tick(self, ms=0, *, arm=None, hand=None):
        self.clock.advance(ms)
        if arm is not None:
            self.arm.capture(**arm)
        if hand is not None:
            self.hand.capture(**hand)
        return self.plugin.tick(CARD)

    def arm_running(self, **hand):
        self.arm.finish("running")
        self.tick(80, arm={"robot_mode": 2}, hand=hand)

    def submit(self, payload):
        return self.plugin.submit(CARD, payload)

    def step(self, values, *, index=0, size=1, first=None, **fields):
        now = self.clock.wall_ms
        if first is None:
            msg = dict(schema="motus.control/1", mode="joint_position", dof=8, ttl_ms=100,
                       source="vla", priority=50, execution_mode="sync_chunk", session_id="run-1",
                       generation=1, chunk_id=1, obs_stamp_ms=now, obs_state=list(self.ready[-1]["values"]),
                       chunk_deadline_ms=now + 8_000)
        else:
            msg = first.copy()
        return msg | dict(seq=index + 1, stamp_ms=now, chunk=dict(index=index, size=size),
                          values=list(values)) | fields

    @property
    def node(self):
        return self.ros.executor_core.add_node.call_args.args[0]

    def published(self, path):
        return self.node.frames.get(f"/franka/{CARD}/{path}", [])

    @property
    def ready(self):
        return self.published("sync/ready")

    @property
    def receipts(self):
        return self.published("sync/receipt")


@pytest.fixture
def hardware(ros, monkeypatch, request):
    # The deployed entry point imports these modules from the driver directory.
    for name in ("hardware", "discovery"):
        monkeypatch.setitem(sys.modules, name, importlib.import_module(f"franka.fr3.{name}"))
    monkeypatch.setitem(sys.modules, "device", importlib.import_module("franka.fr3.device"))
    from franka.fr3 import servo as module

    clock = Clock()
    arm, hand = Backend(clock), Backend(clock, gripper=True)
    if getattr(request, "param", None) == "owned":
        from franka.fr3.hardware import SessionManager

        manager = SessionManager(session_factory=lambda address: OwnedReader(clock, address, gripper=False))
        gripper_manager = SessionManager(session_factory=lambda address: OwnedReader(clock, address, gripper=True))
    else:
        manager, gripper_manager = Mock(), Mock()
        manager.acquire.return_value = arm
        gripper_manager.acquire.return_value = hand
    plugin = module.FrankaServoPlugin({}, namespace="franka", ros2=ros, manager=manager,
                               gripper_manager=gripper_manager, wall_clock=clock.wall,
                               monotonic_clock=clock.monotonic)
    plugin.start()
    harness = Harness(plugin, clock, arm, hand, ros)
    harness.managers = manager, gripper_manager
    harness.stop_grace_ms = int(module.SHUTDOWN_GRACE_S * 1000)
    harness.call("config", robot_ip=IP)
    try:
        yield harness
    finally:
        monkeypatch.setattr(module, "SHUTDOWN_GRACE_S", 0)
        plugin.stop()


@pytest.fixture
def servo(hardware):
    hardware.call("start", input_topic=INPUT, confirm_motion=True, mode="sync_chunk")
    hardware.tick(10, arm={}, hand={})
    assert hardware.ready[-1]["ready"]
    return hardware


def open_owned(harness, instance=CARD, ip=IP, *, mode="sync_chunk"):
    reply = harness.plugin.call_tool("servo", dict(action="start", instance_id=instance, robot_ip=ip,
                                                   input_topic=f"{INPUT}_{instance}", confirm_motion=True, mode=mode))
    assert reply["state"] == "running"
    return tuple(manager._sessions[ip][0] for manager in harness.managers)


def assert_reacquired(managers, ip, prior):
    for manager, old in zip(managers, prior):
        assert not old.owners
        new = manager.acquire(ip, "another-card", exclusive=True)
        try:
            assert new is not old
        finally:
            manager.release(ip, "another-card")


@pytest.mark.parametrize("hardware", ["owned"], indirect=True)
def test_servo_reservation_names_both_endpoints_and_preserves_visual_default(hardware):
    open_owned(hardware)
    for manager in hardware.managers:
        with pytest.raises(RuntimeError, match="reserved for servo control"):
            manager.acquire(IP, "joint-card")
        other_ip = "192.0.2.9"
        manager.acquire(other_ip, "vision", exclusive=True)
        try:
            with pytest.raises(RuntimeError, match="reserved for visual motion"):
                manager.acquire(other_ip, "joint-card")
        finally:
            manager.release(other_ip, "vision")


@pytest.mark.parametrize("hardware", ["owned"], indirect=True)
@pytest.mark.parametrize("failure", ["timeout", "broken-pipe"])
def test_card_stop_releases_both_sessions_without_claiming_a_terminal_receipt(hardware, failure, monkeypatch):
    readers = open_owned(hardware)
    hardware.arm, hardware.hand = readers
    hardware.tick(10, arm={}, hand={})
    start_chunk(hardware)
    hardware.arm_running()
    if failure == "broken-pipe":
        import os
        from franka.fr3 import hardware as transport

        def broken_stop(*_args):
            native = object.__new__(transport.RobotSession)
            read_fd, write_fd = os.pipe()
            os.close(read_fd)
            with os.fdopen(write_fd, "wb") as writer:
                native._process = SimpleNamespace(stdin=writer)
                native._connection_broken = False
                native._break_locked = lambda text: setattr(native, "_error", text)
                try:
                    native._send_locked("STOP test")
                except transport.NativeCommandChannelError as exc:
                    assert isinstance(exc.__cause__, BrokenPipeError)
                    raise

        monkeypatch.setattr(hardware.arm, "stop_motion", broken_stop)
    node = hardware.node
    result = hardware.call("stop")
    expect_state = "error" if failure == "broken-pipe" else "stopping"
    assert result["state"] == expect_state
    if failure == "broken-pipe":
        assert "Native command channel failed" in result["error"]
    assert [entry[0] for entry in hardware.hand.calls] == ["grasp", "STOP"]
    assert not hardware.receipts
    hardware.tick(1)
    assert node.subscriptions and not hardware.receipts
    hardware.tick(hardware.stop_grace_ms - 2)
    assert hardware.call("info")["state"] == expect_state
    for manager in hardware.managers:
        with pytest.raises(RuntimeError, match="reserved for servo control"):
            manager.acquire(IP, "competing-card")
    assert node.subscriptions and not hardware.receipts
    hardware.call("stop")  # A duplicate stop must not extend the original deadline.
    hardware.tick(2)
    info = hardware.call("info")
    assert info["state"] == "error" and info.get("error")
    if failure == "broken-pipe":
        assert "Native command channel failed" in info["error"]
    assert not node.subscriptions and not node.timers and not hardware.receipts
    assert_reacquired(hardware.managers, IP, readers)


@pytest.mark.parametrize("hardware", ["owned"], indirect=True)
def test_driver_stop_releases_other_endpoints_and_cards_after_one_close_fails(hardware, monkeypatch):
    first = open_owned(hardware)
    right = "192.0.2.4"
    second = open_owned(hardware, "right", right)
    hand = first[1]
    original_close = hand.close

    def failed_close():
        hand.stopping = True
        raise RuntimeError("fake Hand reader still stopping")

    monkeypatch.setattr(hand, "close", failed_close)
    from franka.fr3 import servo as module
    monkeypatch.setattr(module, "SHUTDOWN_GRACE_S", 0)
    hardware.plugin.stop()
    with pytest.raises(RuntimeError, match="still stopping"):
        hardware.managers[1].acquire(IP, "another-card")
    assert not any(call.args[0].subscriptions for call in hardware.ros.executor_core.add_node.call_args_list)
    assert not any(frame for call in hardware.ros.executor_core.add_node.call_args_list
                   for topic, frame in call.args[0].frames.items() if topic.endswith("/sync/receipt"))
    original_close()  # Reader has now reaped; ownership on that endpoint can be acquired again.
    assert_reacquired(hardware.managers, IP, first)
    assert_reacquired(hardware.managers, right, second)


def test_without_motion_confirmation_no_command_subscription_or_motion(hardware):
    hardware.call("start", input_topic=INPUT, confirm_motion=False)
    assert not hardware.ros.executor_core.add_node.called
    assert not hardware.arm.calls and not hardware.hand.calls


def test_conflicting_normalized_topics_do_not_start_second_instance(hardware):
    plugin = hardware.plugin
    first = plugin.call_tool("servo", dict(action="start", instance_id="a-b", robot_ip=IP,
                                         input_topic=INPUT, confirm_motion=True, mode="sync_chunk"))
    assert first["state"] == "running"
    assert first["control_interface"]["sync_chunk"]["ready_topic"] == "/franka/a_b/sync/ready"
    conflict = plugin.call_tool("servo", dict(action="start", instance_id="a_b", robot_ip="192.0.2.4",
                                            input_topic=INPUT + "_other", confirm_motion=True))
    assert conflict["state"] == "error"
    assert hardware.ros.executor_core.add_node.call_count == 1
    assert not hardware.arm.calls and not hardware.hand.calls
    assert plugin.call_tool("servo", dict(action="info", instance_id="a-b"))["state"] == "running"


def test_core_config_and_start_confirmation_are_instance_scoped(hardware):
    bundle = DriverBundle([hardware.plugin])

    def call(action, instance, **fields):
        return bundle.dispatch("servo", dict(action=action, instance_id=instance, **fields))

    def rejected(instance, **fields):
        acquisitions = [manager.acquire.call_count for manager in hardware.managers]
        nodes = hardware.ros.executor_core.add_node.call_count
        assert call("start", instance, **fields)["state"] == "error"
        assert [manager.acquire.call_count for manager in hardware.managers] == acquisitions
        assert hardware.ros.executor_core.add_node.call_count == nodes

    bundle.dispatch("servo", {"action": "config", "confirm_motion": True})
    call("config", "confirmed", robot_ip=IP, confirm_motion=True)
    call("config", "other", robot_ip="192.0.2.4")
    rejected("other", input_topics=[INPUT])
    rejected("confirmed", input_topics=[INPUT], confirm_motion=False)
    rejected("confirmed", input_topics=[INPUT], confirm_motion="true")
    rejected("confirmed", input_topics=[INPUT], input_topic=INPUT + "_other")
    rejected("confirmed", input_topics=[INPUT, "not_absolute"])
    rejected("confirmed", input_topics=[])
    rejected("confirmed", input_topics=[INPUT], input_topic=None)
    assert call("start", "confirmed", input_topics=[INPUT, INPUT + "_ignored"])["state"] == "running"
    assert INPUT in hardware.node.subscriptions
    rejected("other", input_topics=[INPUT + "_other"])
    assert call("start", "other", input_topics=[INPUT + "_other"], confirm_motion=True)["state"] == "running"
    assert INPUT + "_other" in hardware.node.subscriptions
    assert call("stop", "other")["state"] == "stopping"
    hardware.hand.finish("succeeded", stop_status="stopped")
    for _ in range(2):
        hardware.clock.advance(80)
        hardware.arm.capture()
        hardware.hand.capture()
        hardware.plugin.tick("other")
    assert call("info", "other")["state"] == "idle"
    rejected("other", input_topics=[INPUT + "_other"])
    assert call("info", "confirmed")["state"] == "running"


def test_malformed_core_config_replay_revokes_cached_confirmation(hardware):
    bundle = DriverBundle([hardware.plugin])

    def call(action, **args):
        return bundle.dispatch("servo", dict(action=action, instance_id=CARD, **args))

    assert call("config", robot_ip=IP, confirm_motion=True)["state"] != "error"
    invalid = call("config", robot_ip=IP, confirm_motion="true")
    start = call("start", input_topics=[INPUT])
    assert invalid["state"] == "error" and invalid.get("adapter_ok") is False
    assert start["state"] == "error"
    for manager in hardware.managers:
        manager.acquire.assert_not_called()
    assert not hardware.ros.executor_core.add_node.called
    assert not hardware.arm.calls and not hardware.hand.calls


def target(offset=0, closure=1):
    return (Q[0] + offset, *Q[1:], closure)


def start_chunk(servo, values=None, **fields):
    msg = servo.step(values if values is not None else target(0.001), **fields)
    assert servo.submit(msg).applied
    return msg


def test_gripper_hysteresis_uses_binary_targets_and_measured_closure(servo):
    for index, (closure, command, width, held) in enumerate([
        (.08, None, .08, False), (.12, None, .08, False), (.40, "grasp", .038, True),
        (.25, None, .038, True), (.12, "set_position", .08, False),
    ], start=1):
        with_hand = len(servo.hand.calls)
        goal = target(0, closure)
        start_chunk(servo, goal, chunk_id=index, seq=index)
        servo.arm_running()
        actions = servo.hand.calls[with_hand:]
        if command is None:
            assert actions == []
        else:
            (action, _, parameters), = actions
            assert action == command and parameters["width_m"] == (0 if held else .08)
            servo.hand.finish()
        servo.arm.finish()
        servo.tick(80, arm={"robot_mode": 1}, hand={"width": width, "is_grasped": held})
        assert len(servo.receipts) == index - 1
        servo.tick(80, arm={}, hand={})
        assert servo.ready[-1]["ready"] and servo.ready[-1]["values"][-1] == pytest.approx(1 - width / .08)
        assert [(r["chunk_id"], r["status"]) for r in servo.receipts] == [
            (i, "completed") for i in range(1, index + 1)
        ]


def test_hand_tail_dispatches_when_arm_succeeds_before_schedule(servo):
    first = start_chunk(servo, target(.001, 1), size=2)
    servo.tick(80, arm={}, hand={})
    goal = target(.002, 0)
    final = servo.step(goal, index=1, size=2, first=first)
    assert servo.submit(final).applied
    servo.arm_running()
    assert [call[0] for call in servo.hand.calls] == ["grasp"]
    servo.hand.finish()
    servo.arm.finish()
    # The simulated native arm completes before the remaining Hand schedule time.
    servo.tick(80, arm={"q": goal[:7], "q_d": goal[:7], "robot_mode": 1},
               hand={"width": .038, "is_grasped": True})
    assert [call[0] for call in servo.hand.calls] == ["grasp", "set_position"]
    assert servo.hand.calls[-1][2]["width_m"] == .08
    assert not servo.receipts
    servo.hand.finish()
    servo.tick(80, arm={}, hand={"width": .08, "is_grasped": False})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={})
    assert [r["status"] for r in servo.receipts] == ["completed"]


def test_locked_control_contract(servo):
    from common.control import parse_descriptor
    from franka.fr3.hardware import JOINT_LOWER, JOINT_UPPER

    raw = DriverBundle([servo.plugin]).dispatch("servo", {"action": "info", "instance_id": CARD})["control_interface"]
    assert servo.call("info")["mode"] == "sync_chunk"
    d = parse_descriptor(raw)
    assert d.mode == "joint_position" and d.dof == 8
    assert raw["units"] == {"angle": "rad", "gripper": "normalized", "time": "s"}
    assert d.joint_names == (*[f"fr3_joint{i}" for i in range(1, 8)], "fr3_gripper")
    assert d.lower == pytest.approx((*[q + .01 for q in JOINT_LOWER], 0.0))
    assert d.upper == pytest.approx((*[q - .01 for q in JOINT_UPPER], 1.0))
    assert d.max_velocity[:7] == pytest.approx([1.45] * 7)
    assert d.max_velocity[7] >= 20.0 and d.max_delta_per_step[7] == 1.0
    assert d.max_delta_per_step[:7] == pytest.approx([.1] * 7)
    assert (d.max_hz, d.expected_hz, d.watchdog_ms, d.max_obs_age_ms) == (14.0, 14.0, 500, 500)
    assert [(g.name, g.offset, g.count, g.mode, g.resource, g.unit) for g in d.groups] == [
        ("arm", 0, 7, "joint_position", "arm", "rad"),
        ("gripper", 7, 1, "joint_position", "gripper", "normalized"),
    ]
    assert raw["force_torque"] is None and raw["urdf_ref"] == "model"
    sync = d.sync_chunk
    assert (sync.max_infer_wait_ms, sync.max_exec_steps, sync.chunk_deadline_ms) == (5000, 50, 45_000)
    assert sync.max_state_drift == pytest.approx([.03] * 7 + [.05])
    assert sync.ready_topic == f"/franka/{CARD}/sync/ready"
    assert sync.receipt_topic == f"/franka/{CARD}/sync/receipt"
    assert [period for period, _ in servo.node.timers] == pytest.approx([1 / 14])
    for topic in (INPUT, f"/franka/{CARD}/state/joint", sync.ready_topic, sync.receipt_topic):
        qos = servo.node.qos[topic]
        assert qos.history == 3  # KEEP_LAST
        if topic == sync.receipt_topic:
            assert (qos.reliability, qos.durability, qos.depth) == (1, 5, 20)  # RELIABLE, TRANSIENT_LOCAL
        else:
            assert (qos.reliability, qos.durability, qos.depth) == (2, 4, 1)  # BEST_EFFORT, VOLATILE


def test_joint_and_ready_publish_same_measured_values_and_increasing_stamps(servo):
    for fields, expected in (({}, 0), ({"width": .04}, .5),
                             ({"width": -.0005}, 1), ({"width": .038, "is_grasped": True}, .525)):
        servo.tick(80, arm={}, hand=fields)
        state = servo.published("state/joint")[-1]
        ready = servo.ready[-1]
        assert state["values"] == ready["values"] == pytest.approx([*Q, expected])
        assert state["stamp_ms"] == ready["stamp_ms"]
    stamps = [state["stamp_ms"] for state in servo.ready]
    assert stamps == sorted(set(stamps))
    assert not servo.arm.calls and not servo.hand.calls


def test_joint_state_never_substitutes_q_d_for_measured_q(servo):
    servo.tick(80, arm={"q_d": target(.001)[:7]}, hand={})
    assert servo.published("state/joint")[-1]["values"][:7] == list(Q)


def spline_boundary(controls, dt, *, end=False):
    p, p1, p2 = controls[-1:-4:-1] if end else controls[:3]
    direction = -1 if end else 1
    return (tuple(p), tuple(direction * 5 * (b - a) / dt for a, b in zip(p, p1)),
            tuple(20 * (a - 2*b + c) / dt**2 for a, b, c in zip(p, p1, p2)))


def test_complete_chunk_dispatches_one_timed_spline_and_ordered_hand_targets(servo):
    servo.tick(80, arm={}, hand={"width": .06})
    goals = [target(.001, 0), target(-.001, 1), target(.002, 0)]
    first = servo.step(goals[0], size=len(goals))
    # Use the mock ROS subscriber for the first point, then drive the same ingest path directly.
    servo.node.subscriptions[INPUT](SimpleNamespace(data=json.dumps(first)))
    for index, values in enumerate(goals[1:], start=1):
        servo.tick(80, arm={}, hand={})
        assert not servo.arm.calls and not servo.hand.calls and not servo.receipts
        assert servo.submit(servo.step(values, index=index, first=first, size=len(goals))).applied
    assert [call[0] for call in servo.arm.calls] == ["TIMED"]
    _, (_, segments, speed, tolerance, timeout), _ = servo.arm.calls[0]
    assert len(segments) == len(goals)
    assert speed == pytest.approx(1.45)
    assert 0 < tolerance <= math.radians(1)
    assert 1 <= timeout <= 45
    last_end = 0
    boundary = (Q, STILL, STILL)
    descriptor = servo.call("info")["control_interface"]
    lower, upper = descriptor["limits"]["lower"][:7], descriptor["limits"]["upper"][:7]
    for (end, controls), expected in zip(segments, goals):
        duration = end - last_end
        assert duration >= .02 and len(controls) == 6
        for control in controls:
            assert all(lo <= pos <= hi for lo, pos, hi in zip(lower, control, upper))
        for joint in zip(*controls):
            for order, limit in ((1, speed * 1.001), (2, 10.), (3, 5000.)):
                derivative = [math.factorial(5) / math.factorial(5 - order) / duration**order *
                              sum((-1)**(order - k) * math.comb(order, k) * joint[i + k]
                                  for k in range(order + 1)) for i in range(6 - order)]
                assert max(map(abs, derivative)) < limit
        for actual, prior in zip(spline_boundary(controls, duration), boundary):
            assert actual == pytest.approx(prior, abs=1e-8)
        boundary = spline_boundary(controls, duration, end=True)
        assert boundary[0] == pytest.approx(expected[:7])
        last_end = end
    assert boundary[1] == pytest.approx(STILL, abs=1e-8)
    assert boundary[2] == pytest.approx(STILL, abs=1e-8)
    assert segments[-1][0] + 3.0 <= timeout  # native minimum 1 s lead-in plus 2 s settle
    assert servo.arm.motion()["status"] == "submitted"
    assert not servo.hand.calls
    servo.tick(80, arm={}, hand={})
    assert not servo.hand.calls and not servo.receipts
    servo.arm.finish("accepted")
    servo.tick(80, arm={}, hand={})
    assert not servo.hand.calls and not servo.receipts
    servo.arm_running()
    assert [call[0] for call in servo.hand.calls] == ["set_position"]
    assert servo.hand.calls[0][2]["width_m"] == pytest.approx(.08)
    arm_started = servo.clock.ms
    for idx, (measured_width, held, action, next_target) in enumerate(
            ((.08, False, "grasp", 0), (.038, True, "set_position", .08)), start=1):
        earliest = arm_started + 1000 + segments[idx - 1][0] * 1000
        servo.hand.finish()
        for _ in range(25):
            servo.tick(80, arm={"robot_mode": 2}, hand={"width": measured_width, "is_grasped": held})
            if len(servo.hand.calls) > idx:
                assert servo.clock.ms >= earliest
                break
        assert len(servo.hand.calls) == idx + 1
        actual, _, parameters = servo.hand.calls[idx]
        assert actual == action and parameters["width_m"] == pytest.approx(next_target)
    assert servo.hand.calls[1][2]["epsilon_outer_m"] >= .038
    assert len(servo.arm.calls) == 1 and not servo.receipts


@pytest.mark.parametrize("closure", [0, .08, .12, .25])
def test_ungrasped_opening_goes_to_full_width(servo, closure):
    servo.tick(80, arm={}, hand={"width": .02})
    start_chunk(servo, target(.001, closure))
    servo.arm_running()
    [(action, _, parameters)] = servo.hand.calls
    assert action == "set_position" and parameters["width_m"] == pytest.approx(.08)


def test_full_open_stops_at_calibrated_max_width(servo):
    servo.tick(80, arm={}, hand={"width": .038, "max_width": .076, "is_grasped": True})
    goal = target(.001, .12)
    start_chunk(servo, goal)
    servo.arm_running()
    [(action, _, parameters)] = servo.hand.calls
    assert action == "set_position" and parameters["width_m"] == pytest.approx(.076)
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": goal[:7], "robot_mode": 1}, hand={"width": .076, "is_grasped": False})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["completed"]
    assert servo.ready[-1]["values"][-1] == pytest.approx(.05)


@pytest.mark.parametrize("repeated", ["arm", "hand"])
def test_completion_requires_new_physical_arm_and_hand_not_just_success(servo, repeated):
    goal = target(.001)
    start_chunk(servo, goal)
    servo.arm_running(width=.064)
    servo.arm.finish()
    servo.hand.finish()
    # A new Python receipt for an SDK-cached sample is not a new physical read.
    stale_backend = servo.arm if repeated == "arm" else servo.hand
    capture_key = "captured_ns" if repeated == "arm" else "sdk_received_ns"
    old_capture = stale_backend.sample[capture_key]
    arm = {"q": goal[:7], "q_d": goal[:7], "robot_mode": 1}
    hand = {"width": .038, "is_grasped": True}
    # Even a new sample with the wrong position or without is_grasped is not convergence.
    servo.tick(80, arm=arm if repeated == "hand" else arm | {"q": target(.02)[:7]},
               hand=hand if repeated == "arm" else hand | {"is_grasped": False})
    assert not servo.receipts
    servo.tick(80, arm=arm | ({capture_key: old_capture} if repeated == "arm" else {}),
               hand=hand | ({capture_key: old_capture} if repeated == "hand" else {}))
    assert not servo.receipts
    servo.tick(80, arm=arm, hand=hand)
    assert not servo.receipts
    servo.tick(80, arm=arm, hand=hand)
    receipt, = servo.receipts
    assert receipt == dict(schema="motus.sync_chunk/1", kind="terminal", source="vla",
                           session_id="run-1", generation=1, chunk_id=1, status="completed",
                           stationary=True, stamp_ms=servo.ready[-1]["stamp_ms"])
    assert servo.ready[-1]["values"] == pytest.approx([*goal[:7], .525])
    servo.tick(80, arm=arm, hand=hand)
    assert servo.receipts == [receipt]


@pytest.mark.parametrize("invalid", ["stale-command", "stale-observation", "drift", "non-finite",
                                     "joint-limit", "wrong-dof", "too-many", "late", "too-long"])
def test_rejected_commands_never_move(servo, invalid):
    now = servo.clock.wall_ms
    patch = {
        "stale-command": {"stamp_ms": now - 101, "obs_stamp_ms": now - 101},
        "stale-observation": {"obs_stamp_ms": now - 5001},
        "drift": {"obs_state": list(target(.031, 0))},
        "non-finite": {"values": list(target(math.nan))},
        "joint-limit": {"values": list(target(5))},
        "wrong-dof": {"dof": 7},
        "too-many": {"chunk": {"index": 0, "size": 51}},
        "late": {"chunk_deadline_ms": now - 1},
        "too-long": {"chunk_deadline_ms": now + 45_001},
    }[invalid]
    outcome = servo.submit(servo.step(target(.001)) | patch)
    assert not outcome.applied
    assert not servo.arm.calls and not servo.hand.calls and not servo.receipts


@pytest.mark.parametrize("stale", ["arm", "hand"])
def test_cached_feedback_cannot_begin_new_chunk(servo, stale):
    servo.tick(501, arm={} if stale == "hand" else None, hand={} if stale == "arm" else None)
    assert not servo.submit(servo.step(target(.001))).applied
    assert not servo.arm.calls and not servo.hand.calls


def test_duplicate_prefix_and_final_do_not_dispatch_or_replay(servo):
    first = start_chunk(servo, target(.001), size=2)
    assert not servo.submit(first).applied
    assert not servo.arm.calls and not servo.hand.calls
    servo.tick(80, arm={}, hand={})
    final = servo.step(target(.002), index=1, first=first, size=2)
    assert servo.submit(final).applied
    assert not servo.submit(final).applied
    servo.arm_running()
    assert len(servo.arm.calls) == len(servo.hand.calls) == 1
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": target(.002)[:7], "robot_mode": 1}, hand={"width": .038, "is_grasped": True})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["completed"]
    servo.tick(80, arm={}, hand={})
    replay = servo.step(target(.002), seq=3, obs_stamp_ms=servo.clock.wall_ms)
    assert not servo.submit(replay).applied
    assert len(servo.arm.calls) == len(servo.hand.calls) == 1


@pytest.mark.parametrize("trigger", ["watchdog", "abort", "pause", "stop"])
def test_double_stop_is_immediate_but_abort_receipt_waits_for_both(servo, trigger, monkeypatch):
    reported = []
    sync_feedback = ControlSink.sync_feedback

    def track_token(sink, state, **flags):
        if flags.get("aborted"):
            assert flags["token"] is sink.sync_abort_token
            reported.append(flags["token"])
        return sync_feedback(sink, state, **flags)

    monkeypatch.setattr(ControlSink, "sync_feedback", track_token)
    start_chunk(servo)
    servo.arm_running()
    if trigger == "watchdog":
        servo.tick(499, arm={"robot_mode": 2})
        assert [call[0] for call in servo.arm.calls] == ["TIMED"]
        assert [call[0] for call in servo.hand.calls] == ["grasp"]
        servo.tick(1)
    elif trigger == "abort":
        servo.plugin.abort(CARD, "vla", "run-1", 1)
    else:
        servo.call(trigger)
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    assert [call[0] for call in servo.hand.calls] == ["grasp", "STOP"]
    assert not servo.receipts and not reported

    servo.arm.finish("cancelled")  # Native sends the arm terminal event before STOP ACK.
    servo.hand.finish("cancelled", stop_status="stopped")
    capture = servo.hand.sample["sdk_received_ns"]
    servo.tick(80, arm={"robot_mode": 2, "dq": (.03, *STILL[1:])}, hand={"sdk_received_ns": capture})
    assert not servo.receipts and not reported
    servo.tick(80, arm={"robot_mode": 1, "dq": STILL}, hand={"sdk_received_ns": capture})
    assert not servo.receipts and not reported
    servo.tick(80, arm={}, hand={"width": .06, "sdk_read_ms": 300})
    assert not servo.receipts and not reported
    servo.tick(80, arm={}, hand={"width": .06, "sdk_read_ms": 5})
    assert not servo.receipts and not reported  # The prior read started before stop; this is sample one.
    servo.tick(80, arm={}, hand={"width": .05})
    assert not servo.receipts and not reported
    servo.tick(80, arm={}, hand={})
    receipt, = servo.receipts
    assert receipt["status"] == "aborted" and receipt["stationary"] is True
    assert (receipt["source"], receipt["session_id"], receipt["generation"], receipt["chunk_id"]) == (
        "vla", "run-1", 1, 1,
    )
    assert receipt["reason"] and len(reported) == 1
    servo.tick(80, arm={}, hand={})
    assert servo.receipts == [receipt]


@pytest.mark.parametrize("failure", ["rejected", "failed"])
def test_native_failure_before_running_never_moves_hand(servo, failure, monkeypatch):
    arm_stop = Mock(wraps=servo.arm.stop_motion)
    monkeypatch.setattr(servo.arm, "stop_motion", arm_stop)
    start_chunk(servo)
    servo.arm.finish("accepted")
    servo.tick(80, arm={}, hand={})
    assert not servo.hand.calls
    servo.arm.finish(failure, error="Native TIMED bounds rejected")
    servo.tick(80, arm={}, hand={})
    # Native already made this arm command terminal, so stop_motion is called
    # but RobotSession does not write a STOP for the dead command.
    arm_stop.assert_called_once()
    assert arm_stop.call_args.args[1] == servo.arm.latest
    assert [call[0] for call in servo.arm.calls] == ["TIMED"]
    assert [call[0] for call in servo.hand.calls] == ["STOP"]
    assert not servo.receipts
    servo.hand.finish("succeeded", stop_status="stopped")
    servo.tick(80, arm={}, hand={})
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["aborted"]


def test_pause_closes_gate_while_timed_write_is_in_flight(servo, monkeypatch):
    entered, release = Event(), Event()
    native_move = servo.arm.move_timed

    def blocked_move(*args, **kwargs):
        command_id = native_move(*args, **kwargs)
        entered.set()
        assert release.wait(3), "test did not release native write"
        return command_id

    monkeypatch.setattr(servo.arm, "move_timed", blocked_move)
    run = servo.plugin._cards[CARD].run
    payload = servo.step(target(.001))
    with ThreadPoolExecutor(max_workers=2) as pool:
        submitted = pool.submit(servo.submit, payload)
        try:
            assert entered.wait(1), "TIMED write was not entered"
            paused = pool.submit(servo.call, "pause")
            assert run.blocked.wait(1), "native write prevented pause from closing the gate"
            assert not submitted.done() and not servo.hand.calls
        finally:
            release.set()
        submitted.result(timeout=2)
        paused.result(timeout=2)
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    assert [call[0] for call in servo.hand.calls] == ["STOP"]
    assert not servo.receipts
    assert not servo.submit(payload).applied
    servo.arm.finish("cancelled")
    servo.hand.finish("succeeded", stop_status="stopped")
    servo.tick(80, arm={}, hand={})
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["aborted"]
    assert [call[0] for call in servo.hand.calls] == ["STOP"]


def test_hand_stop_dispatch_does_not_wait_for_blocked_arm_stop(servo, monkeypatch):
    start_chunk(servo)
    servo.arm_running()
    arm_entered, release_arm, hand_sent = Event(), Event(), Event()
    arm_stop, hand_stop = servo.arm.stop_motion, servo.hand.stop_gripper

    def block_arm(*args, **kwargs):
        arm_entered.set()
        assert release_arm.wait(3), "test did not release the arm STOP"
        return arm_stop(*args, **kwargs)

    def record_hand(*args, **kwargs):
        result = hand_stop(*args, **kwargs)
        hand_sent.set()
        return result

    monkeypatch.setattr(servo.arm, "stop_motion", block_arm)
    monkeypatch.setattr(servo.hand, "stop_gripper", record_hand)
    with ThreadPoolExecutor(max_workers=1) as pool:
        paused = pool.submit(servo.call, "pause")
        try:
            assert arm_entered.wait(1)
            assert hand_sent.wait(1), "Hand STOP was delayed by the blocked arm STOP"
            assert [call[0] for call in servo.hand.calls] == ["grasp", "STOP"]
            assert not servo.receipts
        finally:
            release_arm.set()
        paused.result(timeout=2)
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    servo.arm.finish("cancelled")
    servo.hand.finish("cancelled", stop_status="stopped")
    servo.tick(80, arm={"robot_mode": 1}, hand={})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["aborted"]


def test_already_grasped_hand_stops_and_requires_stop_ack(servo):
    start_chunk(servo)
    servo.arm_running()
    servo.hand.finish()
    servo.tick(80, arm={"robot_mode": 2}, hand={"width": .038, "is_grasped": True})
    servo.call("pause")
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    assert [call[0] for call in servo.hand.calls] == ["grasp", "STOP"]
    servo.arm.finish("cancelled")
    servo.tick(80, arm={"robot_mode": 1}, hand={})
    assert not servo.receipts  # New stationary arm and a fresh hand sample are not a stop ACK.
    servo.hand.finish("succeeded", stop_status="stopped")
    servo.tick(80, arm={}, hand={"is_grasped": False})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={})
    receipt, = servo.receipts
    assert receipt["status"] == "aborted" and receipt["stationary"] is True


def test_arm_motion_between_two_hand_samples_breaks_stop_confirmation(servo):
    start_chunk(servo)
    servo.arm_running()
    servo.call("pause")
    servo.arm.finish("cancelled")
    servo.hand.finish("cancelled", stop_status="stopped")
    servo.tick(80, arm={}, hand={})
    assert not servo.receipts
    servo.tick(80, arm={"robot_mode": 2}, hand={})
    assert not servo.receipts
    servo.tick(80, arm={"robot_mode": 1}, hand={})
    assert not servo.receipts  # Both endpoints need consecutive, not just two qualifying samples.
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["aborted"]


def test_partial_chunk_expires_and_never_replays_hardware_commands(servo):
    first = start_chunk(servo, size=2)
    servo.tick(500)
    assert not servo.arm.calls  # RobotSession.stop_motion has no active TIMED command to cancel.
    assert [call[0] for call in servo.hand.calls] == ["STOP"]
    assert not servo.receipts
    servo.hand.finish("succeeded", stop_status="stopped")
    servo.tick(80, arm={}, hand={})
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["aborted"]
    assert not servo.submit(servo.step(target(), index=1, size=2, first=first)).applied
    assert not servo.arm.calls and [call[0] for call in servo.hand.calls] == ["STOP"]


@pytest.mark.parametrize("interval", [55, 58])
def test_clamped_large_step_admits_nominal_chunk_spacing_without_overspeed(servo, interval):
    first = servo.step(target(.001), size=2)
    assert servo.submit(first).applied
    servo.tick(interval, arm={}, hand={})
    assert not servo.arm.calls and not servo.hand.calls
    final = servo.step(target(.4), index=1, size=2, first=first)
    assert servo.submit(final).verdict is Verdict.CLAMPED
    (kind, (_, segments, speed, *_), _), = servo.arm.calls
    assert kind == "TIMED" and len(segments) == 2
    end, controls = segments[-1]
    assert controls[-1][0] - controls[0][0] == pytest.approx(.1)
    assert max(5 * abs(b[0] - a[0]) / (end - segments[0][0])
               for a, b in zip(controls, controls[1:])) <= speed * 1.001


def test_fifty_step_jitter_waits_for_full_chunk_and_fresh_dual_feedback(servo):
    count = 50
    first = servo.step(target(.099), size=count, chunk_deadline_ms=servo.clock.wall_ms + 45_000)
    receive = servo.node.subscriptions[INPUT]
    receive(SimpleNamespace(data=json.dumps(first)))
    for index in range(1, count):
        servo.tick(55 + index % 4, arm={}, hand={})
        assert not servo.arm.calls and not servo.hand.calls and not servo.receipts
        goal = target(.099 if index % 2 == 0 else 0)
        message = servo.step(goal, index=index, first=first, size=count)
        receive(SimpleNamespace(data=json.dumps(message)))
    (kind, (_, segments, speed, _, timeout), _), = servo.arm.calls
    assert kind == "TIMED" and speed == 1.45 and len(segments) == count
    assert segments[-1][0] + 3 <= timeout < 45
    assert [controls[-1][0] for _, controls in segments] == pytest.approx(
        [target(.099 if index % 2 == 0 else 0)[0] for index in range(count)])
    assert not servo.hand.calls and not servo.receipts

    servo.arm_running()
    assert [call[0] for call in servo.hand.calls] == ["grasp"]
    for _ in range(math.ceil((segments[-1][0] + 1) / .2)):
        servo.tick(200, arm={}, hand={})
    servo.arm.finish()
    servo.hand.finish()
    arm = {"q": goal[:7], "robot_mode": 1}
    hand = {"width": .038, "is_grasped": True}
    servo.tick(80, arm=arm)
    assert not servo.receipts  # New arm feedback is insufficient without a new Hand read.
    servo.tick(80, arm=arm, hand=hand)
    assert not servo.receipts  # First fresh, converged pair.
    servo.tick(80, arm=arm, hand=hand)
    receipt, = servo.receipts
    assert receipt["status"] == "completed" and receipt["stationary"] is True
    assert servo.ready[-1]["values"] == pytest.approx([*goal[:7], .525])


@pytest.mark.parametrize("endpoint", ["arm", "hand"])
def test_fresh_but_unready_feedback_stops_both_channels(servo, endpoint, monkeypatch):
    start_chunk(servo)
    servo.arm_running()
    real_feedback = ControlSink.sync_feedback

    def assert_not_progress(sink, sample, **flags):
        assert not flags.get("progress"), "Unready hardware cannot renew a live lease"
        return real_feedback(sink, sample, **flags)

    monkeypatch.setattr(ControlSink, "sync_feedback", assert_not_progress)
    servo.tick(80, arm={"control_ready": endpoint != "arm"}, hand={"control_ready": endpoint != "hand"})
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    assert [call[0] for call in servo.hand.calls] == ["grasp", "STOP"]
    assert not servo.receipts and not servo.ready[-1]["ready"]


def test_read_started_before_submit_does_not_complete_even_if_it_finishes_later(servo):
    goal = target(.001)
    start_chunk(servo, goal)
    servo.arm_running()
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": goal[:7], "robot_mode": 1}, hand={"width": .038, "is_grasped": True, "sdk_read_ms": 90})
    assert not servo.receipts
    servo.tick(80, arm={}, hand={"sdk_read_ms": 5})
    assert not servo.receipts  # The cross-submit read cannot be sample one.
    servo.tick(80, arm={}, hand={})
    assert [receipt["status"] for receipt in servo.receipts] == ["completed"]


def test_grasp_completion_waits_for_two_fresh_stable_widths(servo):
    goal = target(.001)
    start_chunk(servo, goal)
    servo.arm_running()
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": goal[:7], "robot_mode": 1}, hand={"width": .038, "is_grasped": True})
    assert not servo.receipts and not servo.ready[-1]["ready"]
    servo.tick(80, arm={}, hand={"width": .041})
    assert not servo.receipts and not servo.ready[-1]["ready"]
    capture = servo.hand.sample["sdk_received_ns"]
    servo.tick(80, arm={}, hand={"sdk_received_ns": capture})
    assert not servo.receipts  # Re-reading the 41 mm SDK sample cannot certify stillness.
    servo.tick(80, arm={}, hand={"width": .0415})
    receipt, = servo.receipts
    assert receipt["status"] == "completed" and receipt["stationary"] is True
    assert receipt["stamp_ms"] == servo.ready[-1]["stamp_ms"]
    assert servo.ready[-1]["ready"]


@pytest.mark.parametrize("endpoint", ["arm", "hand"])
def test_nonconverged_sample_resets_completion_stability(servo, endpoint):
    goal = target(.001)
    start_chunk(servo, goal)
    servo.arm_running()
    servo.arm.finish()
    servo.hand.finish()
    arm = {"q": goal[:7], "robot_mode": 1, "dq": STILL}
    hand = {"width": .038, "is_grasped": True}
    servo.tick(80, arm=arm, hand=hand)
    assert not servo.receipts
    servo.tick(80, arm=arm | ({"robot_mode": 2} if endpoint == "arm" else {}),
               hand=hand | ({"is_grasped": False} if endpoint == "hand" else {}))
    assert not servo.receipts
    servo.tick(80, arm=arm, hand=hand)
    assert not servo.receipts  # A new baseline is required after loss of convergence.
    servo.tick(80, arm=arm, hand=hand)
    assert [receipt["status"] for receipt in servo.receipts] == ["completed"]


def test_close_to_zero_and_reopen_reach_measured_terminal_states(servo):
    goal = target(.001)
    start_chunk(servo, goal)
    servo.arm_running()
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": goal[:7], "q_d": goal[:7], "robot_mode": 1}, hand={"width": 0, "is_grasped": True})
    assert servo.ready[-1]["values"][-1] == 1
    assert not servo.ready[-1]["ready"] and not servo.receipts
    servo.tick(80, arm={}, hand={})
    assert servo.ready[-1]["ready"]
    start_chunk(servo, target(.002, 0), chunk_id=2, seq=2)
    servo.arm_running()
    assert servo.hand.calls[-1][0] == "set_position" and servo.hand.calls[-1][2]["width_m"] == .08
    servo.arm.finish()
    servo.hand.finish()
    servo.tick(80, arm={"q": target(.002)[:7], "robot_mode": 1}, hand={"width": .08, "is_grasped": False})
    assert servo.ready[-1]["values"][-1] == 0
    servo.tick(80, arm={}, hand={})
    assert [(r["chunk_id"], r["status"]) for r in servo.receipts] == [(1, "completed"), (2, "completed")]


def test_fixed_deadline_expires_despite_new_moving_feedback(servo):
    deadline = servo.clock.wall_ms + 4_000
    start_chunk(servo, chunk_deadline_ms=deadline)
    servo.arm_running()
    for _ in range(19):
        servo.tick(200, arm={"robot_mode": 2, "dq": (.03, *STILL[1:])}, hand={})
        assert [call[0] for call in servo.arm.calls] == ["TIMED"]
        assert [call[0] for call in servo.hand.calls] == ["grasp"]
    # Wall advances less than monotonic time; fresh progress must not extend the lease.
    servo.clock.advance(120, wall=1)
    servo.arm.capture(robot_mode=2)
    servo.hand.capture()
    servo.tick()
    assert servo.clock.wall_ms < deadline
    assert [call[0] for call in servo.arm.calls] == ["TIMED", "STOP"]
    assert [call[0] for call in servo.hand.calls] == ["grasp", "STOP"]
    assert not servo.receipts
    servo.arm.finish("cancelled")
    servo.hand.finish("cancelled", stop_status="stopped")
    servo.tick(80, arm={"robot_mode": 1, "dq": STILL}, hand={})
    servo.tick(80, arm={}, hand={})
    receipt, = servo.receipts
    assert receipt["status"] == "aborted" and "deadline" in receipt["reason"]
