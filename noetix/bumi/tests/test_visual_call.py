"""Real card with fake ROS/SDK. Events control races without timing sleeps."""
import importlib.util
import json
import sys
import threading
import types
from pathlib import Path

import pytest
import yaml
from test_loco_destination import _load_device
from test_visual_call_contract import Clock, person

BUMI = Path(__file__).resolve().parents[1]


class Executor:
    def __init__(self):
        self.nodes = []
        self.removed = []
        self.fail_remove = False

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.removed.append(node)
        if self.fail_remove:
            raise RuntimeError("remove failed")
        self.nodes.remove(node)


class FakeNode:
    instances = None

    def __init__(self, name):
        self.name = name
        self.publishers = {}
        self.publisher_qos = {}
        self.subscriptions = []
        self.subscription_qos = {}
        self.destroyed = 0
        self.done = threading.Event()
        self.fail_text = False
        if self.instances is not None:
            self.instances.append(self)

    def create_publisher(self, _type, topic, qos):
        self.publisher_qos[topic] = qos
        messages = []

        def publish(message):
            assert self.destroyed == 0, "publishing into a destroyed node"
            if self.fail_text and topic.endswith("response_text"):
                raise RuntimeError("publish failed")
            payload = json.loads(message.data)
            messages.append(payload)
            if payload.get("event") == "response_update":
                self.done.set()
        self.publishers[topic] = messages
        return types.SimpleNamespace(publish=publish)

    def create_subscription(self, _type, topic, callback, qos):
        self.subscriptions.append((topic, callback))
        self.subscription_qos[topic] = qos

    def create_timer(self, _period, callback):
        self.timer = callback

    def destroy_node(self):
        self.destroyed += 1


class Loco:
    def __init__(self, reason=None):
        self.calls = []
        self.reason = reason

    def try_visual_greeting(self, cancel):
        self.calls.append(cancel)
        if self.reason:
            return {"state": "failed", "reason": self.reason, "command_sent": False}
        return {"state": "running", "reason": "action_accepted", "command_sent": True}


@pytest.fixture
def setup_card(monkeypatch):
    _load_device(monkeypatch)
    qos = sys.modules["rclpy.qos"]
    monkeypatch.setattr(qos.ReliabilityPolicy, "RELIABLE", 2, raising=False)
    monkeypatch.setattr(qos, "QoSProfile", lambda **kwargs: types.SimpleNamespace(**kwargs))
    monkeypatch.setattr(sys.modules["rclpy.node"], "Node", FakeNode)
    monkeypatch.syspath_prepend(str(BUMI.parents[1]))
    spec = importlib.util.spec_from_file_location("bumi_visual_call_test", BUMI / "visual_call.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    clock, executor, loco = Clock(), Executor(), Loco()
    plugin = module.VisualCallPlugin({}, "robot", executor, loco, wall=clock.wall, mono=clock.mono)
    yield module, plugin, clock, executor, loco
    plugin.stop()


def start(plugin):
    result = plugin.dispatch("start", {"input_topic": "/robot/camera/color/poses"})
    assert result["state"] == "running", result
    return plugin._active


def send(plugin, session, clock, people, edge=False):
    clock.advance()
    data = {"timestamp": clock.wall(), "count": len(people), "persons": people}
    plugin._receive(session, types.SimpleNamespace(data=json.dumps(data)), False)
    if edge:
        for p in people:
            data = {"event": "gesture_start", "track": p["id"], "gesture": p.get("activity"), "t": round(clock.wall(), 3)}
            plugin._receive(session, types.SimpleNamespace(data=json.dumps(data)), True)


def trigger(plugin, session, clock):
    for _ in range(7):
        send(plugin, session, clock, [])
    for index in range(10):
        send(plugin, session, clock, [person()], edge=index == 1)


def test_bundle_start_is_inert_and_dispatch_is_plain_dict(setup_card):
    _, plugin, _, executor, _ = setup_card
    plugin.start()
    assert not executor.nodes
    assert plugin.dispatch("info", {})["state"] == "idle"
    assert isinstance(plugin.dispatch("unknown", {}), dict)


def test_output_publishers_are_reliable_and_pose_subscribers_are_best_effort(setup_card):
    module, plugin, _, _, _ = setup_card
    node = start(plugin).node
    assert set(node.publisher_qos) == {"/robot/visual_call/events", "/robot/visual_call/response_text"}
    assert set(node.subscription_qos) == {"/robot/camera/color/poses", "/robot/camera/color/poses/gesture"}
    for qos in node.publisher_qos.values():
        assert qos.reliability == module.ReliabilityPolicy.RELIABLE
        assert qos.history == module.HistoryPolicy.KEEP_LAST
        assert qos.durability == module.DurabilityPolicy.VOLATILE
        assert qos.depth == 10
    for qos in node.subscription_qos.values():
        assert qos.reliability == module.ReliabilityPolicy.BEST_EFFORT
        assert qos.depth == 10


def test_full_response_once_and_honest_boundaries(setup_card):
    _, plugin, clock, executor, loco = setup_card
    session = start(plugin)
    trigger(plugin, session, clock)
    node = executor.nodes[0]
    assert node.done.wait(1)
    events = node.publishers["/robot/visual_call/events"]
    texts = node.publishers["/robot/visual_call/response_text"]
    assert len(loco.calls) == len(texts) == 1
    assert sum(e["event"] == "call_detected" for e in events) == 1
    assert events[-1]["response"]["speech_status"] == "submitted"
    assert events[-1]["horizontal_offset"] == 0
    assert events[-1]["capture_delay_checked"] is False
    assert "completed" not in json.dumps(events[-1])
    for _ in range(30):
        send(plugin, session, clock, [person()], edge=True)
    assert len(loco.calls) == 1


@pytest.mark.parametrize("reason", ["robot_busy", "robot_not_ready"])
def test_busy_is_skipped_without_text_or_call_event(setup_card, reason):
    _, plugin, clock, executor, loco = setup_card
    loco.reason = reason
    session = start(plugin)
    trigger(plugin, session, clock)
    node = executor.nodes[0]
    assert node.done.wait(1)
    assert not node.publishers["/robot/visual_call/response_text"]
    assert not any(e["event"] == "call_detected" for e in node.publishers["/robot/visual_call/events"])
    assert plugin.dispatch("info", {})["last_event"]["reason"] == reason


def test_publication_failure_never_retries_wave_or_text(setup_card):
    _, plugin, clock, executor, loco = setup_card
    session = start(plugin)
    executor.nodes[0].fail_text = True
    trigger(plugin, session, clock)
    assert executor.nodes[0].done.wait(1)
    assert len(loco.calls) == 1
    assert plugin.dispatch("info", {})["last_event"]["response"]["speech_status"] == "failed"


def test_stale_clears_confirmation_and_heartbeat_is_pose_not_gesture(setup_card):
    _, plugin, clock, executor, _ = setup_card
    session = start(plugin)
    for _ in range(7):
        send(plugin, session, clock, [])
    for _ in range(4):
        send(plugin, session, clock, [person()], edge=True)
    assert plugin._tracker.candidates
    clock.advance(1)
    executor.nodes[0].timer()
    assert plugin.dispatch("info", {})["status"] == "stale"
    assert not plugin._tracker.candidates


def test_stop_during_node_creation_does_not_revive_or_leak(setup_card, monkeypatch):
    module, plugin, _, _, _ = setup_card
    entered, release = threading.Event(), threading.Event()
    nodes = []

    class BlockingNode(FakeNode):
        instances = nodes

        def __init__(self, name):
            entered.set()
            assert release.wait(2)
            super().__init__(name)
    monkeypatch.setattr(module, "Node", BlockingNode)
    results = []
    thread = threading.Thread(target=lambda: results.append(plugin.dispatch("start", {"input_topic": "/poses"})))
    thread.start()
    assert entered.wait(1)
    plugin.stop()
    assert plugin.dispatch("info", {})["state"] == "stopping"
    release.set()
    thread.join(2)
    assert not thread.is_alive()
    assert nodes[0].destroyed == 1
    assert plugin.dispatch("info", {})["state"] == "idle"
    assert not plugin._sessions


@pytest.mark.parametrize("already_sent", [False, True])
def test_stop_cancels_pending_response_without_resetting_sent_wave(setup_card, already_sent):
    _, plugin, clock, executor, loco = setup_card
    entered = threading.Event()

    def blocking(cancel):
        loco.calls.append("wave" if already_sent else "reserved")
        entered.set()
        assert cancel.wait(2)
        return {"state": "running" if already_sent else "cancelled", "command_sent": already_sent, "reason": "cancelled"}
    loco.try_visual_greeting = blocking
    session = start(plugin)
    node = executor.nodes[0]
    trigger(plugin, session, clock)
    assert entered.wait(1)
    plugin.stop()
    assert node.destroyed == 1
    assert not node.publishers["/robot/visual_call/response_text"]
    assert not session.worker.is_alive()
    assert len(loco.calls) == 1  # no reset or repeat command
    send(plugin, session, clock, [person()], edge=True)
    assert len(loco.calls) == 1
    assert plugin.dispatch("info", {})["state"] == "idle"


def test_concurrent_idempotent_stop_and_restart(setup_card):
    _, plugin, _, executor, _ = setup_card
    session = start(plugin)
    node = executor.nodes[0]
    barrier = threading.Barrier(9)
    threads = [threading.Thread(target=lambda: (barrier.wait(), plugin.stop())) for _ in range(8)]
    for thread in threads:
        thread.start()
    barrier.wait()
    for thread in threads:
        thread.join(2)
        assert not thread.is_alive()
    assert node.destroyed == 1 and len(executor.removed) == 1
    assert not session.worker.is_alive()
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert start(plugin) is not session


def test_remove_failure_still_destroys_and_joins(setup_card):
    _, plugin, _, executor, _ = setup_card
    session = start(plugin)
    node = executor.nodes[0]
    executor.fail_remove = True
    plugin.stop()
    assert node.destroyed == 1
    assert not session.worker.is_alive()
    assert not plugin._sessions


def test_partial_start_failure_is_cleaned(setup_card, monkeypatch):
    module, plugin, _, _, _ = setup_card
    nodes = []

    class BrokenNode(FakeNode):
        instances = nodes

        def create_subscription(self, *_args):
            raise RuntimeError("subscription failed")
    monkeypatch.setattr(module, "Node", BrokenNode)
    assert plugin.dispatch("start", {"input_topic": "/poses"})["state"] == "error"
    assert nodes[0].destroyed == 1
    plugin.stop()
    assert nodes[0].destroyed == 1


def test_atomic_config_and_cancel_during_response(setup_card):
    _, plugin, clock, _, loco = setup_card
    entered = threading.Event()

    def blocking(cancel):
        entered.set()
        assert cancel.wait(2)
        return {"command_sent": False, "state": "cancelled", "reason": "cancelled"}
    loco.try_visual_greeting = blocking
    session = start(plugin)
    previous = plugin.dispatch("info", {})["config"]
    assert not plugin.dispatch("config", {"cooldown_s": 12, "response_action": "nod"})["ok"]
    assert plugin.dispatch("info", {})["config"] == previous
    trigger(plugin, session, clock)
    assert entered.wait(1)
    assert plugin.dispatch("config", {"allow_static_raise": False, "response_text": "你好"})["ok"]
    assert session.task_cancel is None or session.task_cancel.is_set()
    assert session.node.done.wait(1)
    assert not session.node.publishers["/robot/visual_call/response_text"]


@pytest.mark.parametrize("inputs", [[], ["/poses/gesture"], ["/poses/gesture", "/poses/gesture"],
                                    ["/a/poses", "/b/poses/gesture"], ["relative"], ["/x/skeleton"]])
def test_bad_wiring_fails_before_allocating_resources(setup_card, inputs):
    _, plugin, _, executor, _ = setup_card
    assert not plugin.dispatch("start", {"input_topics": inputs})["ok"]
    assert not executor.nodes


def test_reverse_input_order_resolves_same_instance(setup_card):
    _, plugin, _, _, _ = setup_card
    result = plugin.dispatch("start", {"input_topics": ["/poses/gesture", "/poses"]})
    assert result["ok"]
    assert [p["topic"] for p in result["topic_in"]] == ["/poses", "/poses/gesture"]


def test_bundle_manifest_resources_and_packaging(setup_card, monkeypatch):
    _, _, _, executor, _ = setup_card
    device, _ = _load_device(monkeypatch)
    monkeypatch.setattr(sys.modules["rclpy.node"], "Node", FakeNode)
    monkeypatch.setitem(sys.modules, "device", device)
    monkeypatch.setitem(sys.modules, "rclpy.executors", types.ModuleType("rclpy.executors"))
    spec = importlib.util.spec_from_file_location("bumi_visual_call_bundle_test", BUMI / "main.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cfg = {"plugins": {name: {"enabled": True} for name in
                       ("loco", "loco_servo", "speaker", "vision_capture", "visual_call", "live_stream")}}
    bundle = module.BumiDeviceBundle(cfg, "robot", executor, object(), object())
    tools = bundle.get_all_tools()
    assert {"visual_call", "live_stream", "vision_capture"} <= {tool["name"] for tool in tools}
    assert next(p for p in bundle._plugins if type(p).__name__ == "VisualCallPlugin")._loco is bundle._plugins[0]
    for tool in tools:
        assert tool["inputSchema"]["x-resource"]
        assert not any(k.startswith("x-") for k in tool)
    manifest = yaml.safe_load((BUMI / "driver.yaml").read_text(encoding="utf-8"))
    assert {"name": "visual_call", "type": "actuator"} in manifest["cards"]
    assert manifest["build_context_extras"] == ["../../common"]
    card_lines = (BUMI / "driver.yaml").read_text(encoding="utf-8").split("cards:\n", 1)[1].splitlines()
    assert all(line.strip().startswith("- {") and line.strip().endswith("}") for line in card_lines if line.strip())
    dockerfile = (BUMI / "Dockerfile").read_text()
    for name in ("visual_call.py", "visual_call_contract.py"):
        assert f"COPY {name} /work/{name}" in dockerfile
    assert yaml.safe_load((BUMI / "config.yaml").read_text(encoding="utf-8"))["plugins"]["visual_call"]["enabled"] is False


def test_real_loco_uses_only_swing_and_default_and_refuses_busy(setup_card, monkeypatch):
    _module, _plugin, _, _executor, _loco = setup_card
    device, _ = _load_device(monkeypatch)
    monkeypatch.setattr(device, "_get_control_cmd", lambda name: name)
    monkeypatch.setattr(device, "_get_default_cmd", lambda: "DEFAULT")

    class High:
        mode = 2

        def __init__(self):
            self.calls = []

        def get_mode(self):
            return self.mode

        def publish_cmd(self, x, y, z, command, index):
            self.calls.append(command)
            if command == "SWING":
                self.mode = 8
    high = High()
    loco = device.LocoPlugin({}, "robot", None, high)
    cancel = threading.Event()
    assert loco.try_visual_greeting(cancel)["command_sent"]
    assert high.calls == ["SWING", "DEFAULT"]
    high.calls.clear()
    for mode in (0, 1, 4, 8, 23, 26):
        high.mode = mode
        assert loco.try_visual_greeting(cancel)["reason"] == "robot_not_ready"
    high.mode = 2
    loco._body_action = "teaching"
    assert loco.try_visual_greeting(cancel)["reason"] == "robot_busy"
    loco._body_action = None
    loco._rotate_state["state"] = "running"
    assert loco.try_visual_greeting(cancel)["reason"] == "robot_busy"
    assert high.calls == []


def test_servo_reservation_closes_start_race_and_suppresses_zero_writer(setup_card, monkeypatch):
    device, _ = _load_device(monkeypatch)
    monkeypatch.syspath_prepend(str(BUMI.parents[1]))
    spec = importlib.util.spec_from_file_location("bumi_servo_visual_test", BUMI / "loco_servo.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    calls = []
    high = types.SimpleNamespace(get_mode=lambda: 2, publish_cmd=lambda *args: calls.append(args))
    loco = device.LocoPlugin({}, "robot", None, high)
    servo = module.LocoServoPlugin({}, "robot", Executor(), high, loco_plugin=loco)
    assert servo.reserve_visual_greeting()
    assert servo.dispatch("start", {"input_topic": "/velocity"})["state"] == "error"
    servo._publish_zero()
    assert not calls
    servo.release_visual_greeting()
    servo._running = True
    assert not servo.reserve_visual_greeting()
    assert loco.try_visual_greeting(threading.Event())["reason"] == "robot_busy"


def test_greeting_reservation_blocks_competing_manual_action_atomically(setup_card, monkeypatch):
    device, _ = _load_device(monkeypatch)
    entered, release = threading.Event(), threading.Event()
    calls = []

    def get_mode():
        entered.set()
        assert release.wait(2)
        return 2
    high = types.SimpleNamespace(get_mode=get_mode, publish_cmd=lambda *args: calls.append(args))
    loco = device.LocoPlugin({}, "robot", None, high)
    cancel = threading.Event()
    results = []
    worker = threading.Thread(target=lambda: results.append(loco.try_visual_greeting(cancel)))
    worker.start()
    assert entered.wait(1)
    assert loco.dispatch("wave", {"_tool_name": "semantic_action"})["command_sent"] is False
    assert loco.try_visual_greeting(threading.Event())["reason"] == "robot_busy"
    cancel.set()
    release.set()
    worker.join(2)
    assert not worker.is_alive()
    assert not calls
    assert results[0]["state"] == "cancelled"


@pytest.mark.parametrize("command_sent", [False, True])
def test_watchdog_cancels_pending_response_and_submits_no_text(setup_card, command_sent):
    _, plugin, clock, executor, loco = setup_card
    entered = threading.Event()

    def blocking(cancel):
        entered.set()
        assert cancel.wait(2)
        return {"state": "running" if command_sent else "cancelled", "command_sent": command_sent,
                "reason": "action_accepted" if command_sent else "cancelled"}
    loco.try_visual_greeting = blocking
    session = start(plugin)
    node = executor.nodes[0]
    trigger(plugin, session, clock)
    assert entered.wait(1)
    clock.advance(1)
    node.timer()
    assert node.done.wait(1)
    assert not node.publishers["/robot/visual_call/response_text"]
    events = node.publishers["/robot/visual_call/events"]
    assert not any(event["event"] == "call_detected" for event in events)
    assert events[-1]["response"]["command_sent"] is command_sent
    assert events[-1]["response"]["speech_status"] == "cancelled"
    assert plugin.dispatch("info", {})["status"] == "stale"


def test_destroy_failure_retains_handle_until_retry_succeeds(setup_card, monkeypatch):
    _, plugin, _, executor, _ = setup_card
    start(plugin)
    node = executor.nodes[0]
    calls = []

    def destroy():
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("temporary destroy failure")
        node.destroyed += 1
    monkeypatch.setattr(node, "destroy_node", destroy)
    plugin.stop()
    assert plugin.dispatch("info", {})["state"] == "idle"
    assert node.destroyed == 1 and len(calls) >= 2
