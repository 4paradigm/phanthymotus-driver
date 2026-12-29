"""Exercise the isolated Tianyi controller with real IPC and a fake chassis."""

import errno
import importlib.util
import json
import os
from pathlib import Path
import socket
import sys
import threading
import time
import types

import pytest

from test_tianyi_sdk_worker import native_worker


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "x-humanoid/tianyi2.0"


class Node:
    def __init__(self, name, context=None):
        self.name, self.context = name, context
        self.subscriptions = []
        self.destroyed = False

    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions.append((kind, topic, callback, qos))
        return object()

    def destroy_node(self):
        self.destroyed = True


class Executor:
    def __init__(self):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)

    def remove_node(self, node):
        self.nodes.remove(node)


def command(seq=1, values=None, **extra):
    stamp = int(time.time() * 1000)
    return {"schema": "motus.control/1", "mode": "twist", "dof": 6,
            "values": [0.1, 0, 0, 0, 0, 0.1] if values is None else values,
            "source": "navi", "seq": seq, "priority": 0,
            "stamp_ms": stamp, "obs_stamp_ms": stamp, "ttl_ms": 200, **extra}


def send(card, payload):
    card._on_message(types.SimpleNamespace(data=json.dumps(payload)))


def wait_info(card, predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    info = None
    while time.monotonic() < deadline:
        info = card.dispatch("info", {})
        if predicate(info):
            return info
        time.sleep(0.005)
    pytest.fail(f"controller did not reach expected state: {info!r}")


def stats(info):
    return info["backend"]["native"]["stats"] or {}


def process_alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    stat = Path(f"/proc/{pid}/stat")
    try:
        # A killed control process cannot reap its native child on Linux.
        # A zombie has exited and cannot execute or refresh a motion lease.
        if stat.read_text().rsplit(")", 1)[1].split()[0] == "Z":
            return False
    except FileNotFoundError:
        pass
    return True


@pytest.fixture
def process_setup(monkeypatch, native_worker):
    for name in ("rclpy", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    sys.modules["rclpy.node"].Node = Node
    qos = sys.modules["rclpy.qos"]
    qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
    qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    sys.modules["std_msgs.msg"].String = types.SimpleNamespace
    sys.modules["std_msgs.msg"].Bool = types.SimpleNamespace
    monkeypatch.syspath_prepend(str(ROOT))
    monkeypatch.syspath_prepend(str(DRIVER))
    spec = importlib.util.spec_from_file_location(
        "tianyi_loco_servo_process_test", DRIVER / "loco_servo_process.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    cards = []
    ros = types.SimpleNamespace(ctx_core=object(), ctx_tianyi=object(),
                                executor_core=Executor(), executor_tianyi=Executor())

    def create(*, start=True, **config):
        config = {"dry_run": False, "sdk_binary": str(native_worker),
                  "sdk_host": "ok", **config}
        card = module.LocoServoPlugin(config, "ubuntu", ros)
        cards.append(card)
        if start:
            result = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
            assert result["state"] == "running", result
            time.sleep(0.005)  # Commands must follow the start timestamp barrier.
        return card

    yield types.SimpleNamespace(module=module, ros=ros, create=create)

    for card in reversed(cards):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            try:
                if card.stop().get("state") == "idle":
                    break
            except (OSError, RuntimeError):
                break
            time.sleep(0.03)
        child = card._process
        if child is not None and child.poll() is None:
            child.terminate()
            child.wait(timeout=2)
        for name in ("_control_socket", "_data_socket"):
            channel = getattr(card, name, None)
            if channel is not None:
                channel.close()


def test_process_start_is_inert_and_parent_keeps_ros_subscription(process_setup):
    card = process_setup.create(start=False)
    card.start()
    assert card._process is None
    assert not process_setup.ros.executor_core.nodes
    info = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert info["dispatch"]["mode"] == "process_worker"
    assert info["dispatch"]["worker_pid"] == card._process.pid != os.getpid()
    assert info["dispatch"]["worker_alive"]
    assert info["dispatch"]["controller_mode"] == "dedicated_worker"
    node = process_setup.ros.executor_core.nodes[0]
    assert node.context is process_setup.ros.ctx_core
    assert node.subscriptions[0][1] == "/actucore/navi/cmd"
    assert info["backend"]["state"] == "ready"
    assert info["counts"]["accepted"] == 0


def test_continuous_10hz_commands_keep_one_native_action(process_setup):
    card = process_setup.create()
    started = time.monotonic()
    for seq in range(1, 9):
        time.sleep(max(0, started + (seq - 1) * 0.1 - time.monotonic()))
        send(card, command(seq))
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 8)
    assert stats(info)["set_attempts"] == 8
    assert stats(info)["action_starts"] == 1
    assert stats(info)["confirmed_stops"] == 0
    assert info["counts"]["holds"] == info["counts"]["dropped"] == 0


def test_parent_waiting_for_info_does_not_block_child_command_execution(process_setup, monkeypatch):
    card = process_setup.create()
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    entered, release = threading.Event(), threading.Event()
    reader = card._read_reply
    failures = []

    def delayed_reply():
        if threading.current_thread().name == "blocked-parent-info":
            entered.set()
            assert release.wait(2), "test did not release parent RPC reader"
        return reader()

    monkeypatch.setattr(card, "_read_reply", delayed_reply)

    def request_info():
        try:
            card.dispatch("info", {})
        except BaseException as exc:
            failures.append(exc)

    thread = threading.Thread(target=request_info, name="blocked-parent-info")
    thread.start()
    try:
        assert entered.wait(1)
        for seq in range(2, 6):
            send(card, command(seq))
            time.sleep(0.08)
    finally:
        release.set()
        thread.join(timeout=2)
    assert not thread.is_alive() and not failures
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 5)
    assert stats(info)["action_starts"] == 1
    assert stats(info)["confirmed_stops"] == 0


def test_zero_pause_resume_and_handover_keep_confirmed_stop_semantics(process_setup):
    card = process_setup.create()
    send(card, command())
    moving = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    send(card, command(2, [0] * 6))
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 2)
    assert info["output"] == [0] * 6
    assert stats(info)["confirmed_stops"] == 0
    assert info["backend"]["action_id"] == moving["backend"]["action_id"] != 0
    assert card.dispatch("pause", {})["state"] == "paused"
    assert stats(card.dispatch("info", {}))["confirmed_stops"] == 1
    send(card, command(3))
    assert card.dispatch("resume", {})["state"] == "running"
    time.sleep(0.02)
    info = card.dispatch("info", {})
    assert info["counts"]["accepted"] == 2 and info["output"] == [0] * 6
    send(card, command(4))
    wait_info(card, lambda item: item["counts"]["accepted"] == 3)
    assert card.pause_for_explicit_command("nav.move_to") is True
    before = card.dispatch("info", {})
    assert before["output"] == [0] * 6
    assert stats(before)["confirmed_stops"] == 2
    send(card, command(5, [0] * 6))
    time.sleep(0.04)
    after = card.dispatch("info", {})
    assert after["yielded_to_explicit_command"]
    assert after["backend"]["native"]["sequence"] == before["backend"]["native"]["sequence"]


def test_old_epoch_packet_cannot_replay_after_resume(process_setup, monkeypatch):
    card = process_setup.create()
    packets = []
    original_flush = card._outbox.flush

    class RecordingSocket:
        def __init__(self, channel):
            self.channel = channel

        def send(self, packet):
            sent = self.channel.send(packet)
            packets.append(packet)
            return sent

    monkeypatch.setattr(card._outbox, "flush", lambda channel: original_flush(RecordingSocket(channel)))
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert packets
    old_packet = json.loads(packets[0])
    assert old_packet["kind"] == "motion"
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    time.sleep(0.005)
    # Make all command-level checks pass: the old transport epoch must reject it.
    old_packet["data"] = json.dumps(command(100))
    old_packet["received_at"] = [time.monotonic(), int(time.time() * 1000)]
    card._data_socket.send(json.dumps(old_packet).encode())
    time.sleep(0.06)
    assert card.dispatch("info", {})["counts"]["accepted"] == 1
    send(card, command(2))
    wait_info(card, lambda item: item["counts"]["accepted"] == 2)


@pytest.mark.parametrize("extra,reason", [
    ({"schema": "wrong"}, "schema"),
    ({"stamp_ms": "expired"}, "expired"),
    ({"obs_stamp_ms": 0}, "observation"),
])
def test_process_preserves_schema_ttl_and_observation_checks(process_setup, extra, reason):
    card = process_setup.create()
    if extra.get("stamp_ms") == "expired":
        time.sleep(0.24)
        extra = {"stamp_ms": int(time.time() * 1000) - 210}
    send(card, command(**extra))
    info = wait_info(card, lambda item: item["counts"]["received"] == 1)
    assert info["counts"]["accepted"] == 0
    assert reason in info["last"]["reason"]
    assert stats(info).get("set_attempts", 0) == 0


@pytest.mark.parametrize("issue", ["no_obs", "long_ttl"])
def test_navi_missing_observation_and_excessive_ttl_never_move(process_setup, issue):
    card = process_setup.create()
    payload = command()
    if issue == "no_obs":
        del payload["obs_stamp_ms"]
    else:
        payload["ttl_ms"] = 5000
    send(card, payload)
    info = wait_info(card, lambda item: item["counts"]["received"] == 1)
    assert info["last"]["verdict"] == "REJECTED"
    assert info["counts"]["accepted"] == 0 and not any(info["output"])
    assert stats(info).get("set_attempts", 0) == 0
    send(card, command(2))
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)


def test_navi_bad_wiring_never_spawns_or_revokes_an_existing_worker(process_setup):
    card = process_setup.create(start=False, dry_run=True)
    topic = "/navi/a"
    bad = {"input_topic": topic, "input_topics": [topic, "/navi/b"], "dry_run": False}
    result = card.dispatch("start", bad)
    assert result["state"] == "error" and card._process is None and not card._nodes
    assert card._epoch == 0 and card._config["dry_run"]
    result = card.dispatch("start", {"input_topics": [topic]})
    assert result["state"] == "running" and result["dry_run"]
    original = (card._epoch, card._subscription_generation, card._process)
    for args in (bad, {"input_topic": "/navi/b"}, {"input_topic": topic, "min_wz": -1}):
        assert card.dispatch("start", args)["state"] == "error"
        assert original == (card._epoch, card._subscription_generation, card._process)
        assert card._outbox.info()["active"] and card._config["dry_run"]
    time.sleep(.01)
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert info["counts"]["dry_run_commands"] == 1 and not info["backend"]["connected"]


@pytest.mark.parametrize("section,problem", [
    (None, "映射"),
    ([], "映射"),
    ("true", "映射"),
    ({"enabled": 1}, "loco_servo.enabled"),
    ({"speed_preset": "slow", "min_vx": .2}, "min_vx"),
    ({"max_wz": 1.0, "wz_limit": 2.0}, "wz_limit"),
    ({"speed_preset": "typo", "dry_run": False}, "speed_preset"),
    ({"dry_run": "false"}, "dry_run"),
    ({"rotate_only": 0}, "rotate_only"),
    ({"require_standing": None}, "require_standing"),
    ({"enabled": True, "dry_run": False, "expected_hz": 0}, "expected_hz"),
    ({"enabled": True, "dry_run": 0}, "dry_run"),
    ({"response": []}, "response"),
    ({"response": {"vx": {"gain": 1, "delay_s": 0, "settling_s": 0,
                          "source": "configured", 7: 1}}}, "TypeError"),
    ({"enabled": False, "dry_run": "false"}, None),
])
def test_navi_invalid_mount_skips_only_the_servo(process_setup, monkeypatch, capsys, section, problem):
    from test_tianyi_loco_servo import load_bundle

    monkeypatch.setitem(sys.modules, "loco_servo_process", process_setup.module)
    # Another enabled tool must still be discoverable and callable over MCP.
    light = types.SimpleNamespace(
        get_tool=lambda: {"name": "light", "type": "actuator"},
        dispatch=lambda action, args: {"state": "idle"}, stop=lambda: None)
    monkeypatch.setitem(sys.modules, "light", types.SimpleNamespace(LightPlugin=lambda *_: light))
    plugins = {"light": {"enabled": True}, "loco_servo": section}
    bundle = load_bundle()({"plugins": plugins}, "lab", process_setup.ros, None)
    bundle.start_all()
    try:
        log = capsys.readouterr().out
        assert bundle._loco_servo is None
        assert [tool["name"] for tool in bundle.get_all_tools()] == ["light"]
        assert bundle.dispatch("light", {"action": "info"}) == {"state": "idle"}
        assert bundle.dispatch("loco_servo", {"action": "start", "dry_run": False}) is None
        assert not process_setup.ros.executor_core.nodes and not process_setup.ros.executor_tianyi.nodes
        assert "LocoServoPlugin loaded" not in log
        if problem is None:
            assert "loco_servo" not in log
        else:
            assert "plugins.loco_servo" in log and problem in log and "跳过" in log
            assert "仅允许空跑" not in log
            if not isinstance(section, dict):
                assert "loco_servo.enabled" not in log
    finally:
        bundle.stop_all()


@pytest.mark.parametrize("section,restricted", [({}, True), ({"enabled": True}, False)])
def test_navi_missing_dry_run_defaults_to_no_output(process_setup, monkeypatch, section, restricted):
    from test_tianyi_loco_servo import load_bundle

    monkeypatch.setitem(sys.modules, "loco_servo_process", process_setup.module)
    bundle = load_bundle()({"plugins": {"loco_servo": section}}, "lab", process_setup.ros, None)
    bundle.start_all()
    try:
        info = bundle.dispatch("loco_servo", {"action": "info"})
        assert info["dry_run"] and info["dry_run_only"] is restricted
        assert info["state"] == "idle" and not info["backend"]["connected"]
        assert bundle._loco_servo._process is None and not bundle._loco_servo._nodes
    finally:
        bundle.stop_all()


def test_navi_legacy_mount_stays_dry_across_worker_start_and_config(process_setup, monkeypatch):
    from test_tianyi_loco_servo import load_bundle

    monkeypatch.setitem(sys.modules, "loco_servo_process", process_setup.module)
    bundle = load_bundle()({"plugins": {"loco_servo": {"dry_run": False}}},
                           "lab", process_setup.ros, None)
    card = bundle._loco_servo
    topic = {"input_topic": "/actucore/navi/cmd"}
    try:
        # Reject before spawning or attempting SDK access.
        for action in ("config", "start"):
            assert card.dispatch(action, {**topic, "dry_run": False})["state"] == "error"
            assert card._process is None and not card._nodes
        info = card.dispatch("start", topic)
        assert info["dry_run_only"] and info["dry_run"] and not info["backend"]["connected"]
        epoch = card._epoch
        for action in ("config", "start"):
            result = card.dispatch(action, {**topic, "enabled": True, "dry_run": False})
            assert result["state"] == "error" and "enabled" in result["error"]
            assert card._epoch == epoch and card._outbox.info()["active"]
        time.sleep(.01)
        send(card, command())
        info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
        assert not info["backend"]["connected"] and info["counts"]["published"] == 0
    finally:
        bundle.stop_all()


def test_navi_bad_min_wz_config_or_head_topic_does_not_revoke_session(process_setup):
    card = process_setup.create(start=False)
    for started in (False, True):
        if started:
            assert card.dispatch("start", {"input_topic": "/navi/cmd"})["state"] == "running"
        original = (card._process, card._epoch, card._subscription_generation)
        for action, args in (("config", {"min_wz": -1}), ("config", {"min_wz": True}),
                             ("start", {"input_topic": "/navi/head_cmd"})):
            assert card.dispatch(action, args)["state"] == "error"
            assert original == (card._process, card._epoch, card._subscription_generation)
    assert card._outbox.info()["active"]
    time.sleep(.01)
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert stats(info)["set_attempts"] == 1


def test_process_preserves_sequence_arbitration(process_setup):
    card = process_setup.create()
    original = command()
    send(card, original)
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    send(card, original)
    info = wait_info(card, lambda item: item["counts"]["dropped"] == 1)
    assert "seq" in info["last"]["reason"]
    assert stats(info)["set_attempts"] == 1


def test_process_preserves_priority_between_sources(process_setup):
    card = process_setup.create()
    send(card, command(source="owner", priority=10))
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    send(card, command(source="other", priority=0))
    info = wait_info(card, lambda item: item["counts"]["dropped"] == 1)
    assert "outranked" in info["last"]["reason"]
    assert stats(info)["set_attempts"] == 1


def test_standing_age_uses_original_callback_time_not_child_receipt(process_setup):
    card = process_setup.create(require_standing=True, standing_topic="/verified/standing")
    card._on_standing(types.SimpleNamespace(data=True))
    wait_info(card, lambda item: not item["posture_problem"])
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    stale_at = (time.monotonic() - 2, int(time.time() * 1000) - 2000)
    card._outbox.put_standing(True, card._subscription_generation, received_at=stale_at)
    card._outbox.flush(card._data_socket)
    wait_info(card, lambda item: "stale" in item["posture_problem"])
    send(card, command(2))
    info = wait_info(card, lambda item: item["counts"]["received"] == 2)
    assert info["counts"]["accepted"] == 1 and info["output"] == [0] * 6


def test_standing_false_received_while_paused_revokes_motion_before_resume(process_setup):
    card = process_setup.create(require_standing=True, standing_topic="/verified/standing")
    card._on_standing(types.SimpleNamespace(data=True))
    wait_info(card, lambda item: not item["posture_problem"])
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert card.dispatch("pause", {})["state"] == "paused"
    card._on_standing(types.SimpleNamespace(data=False))
    assert card.dispatch("resume", {})["state"] == "running"
    time.sleep(0.005)
    send(card, command(2))
    info = wait_info(card, lambda item: item["counts"]["received"] == 2)
    assert info["counts"]["accepted"] == 1
    assert info["posture_problem"] and info["output"] == [0] * 6


def test_old_standing_callback_cannot_reauthorize_motion_after_resume(process_setup):
    card = process_setup.create(require_standing=True, standing_topic="/verified/standing")
    old_callback = process_setup.ros.executor_tianyi.nodes[0].subscriptions[0][2]
    old_callback(types.SimpleNamespace(data=True))
    wait_info(card, lambda item: not item["posture_problem"])
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    time.sleep(0.005)
    old_callback(types.SimpleNamespace(data=True))
    send(card, command(2))
    refused = wait_info(card, lambda item: item["counts"]["received"] == 2)
    assert refused["counts"]["accepted"] == 1 and refused["posture_problem"]
    new_callback = process_setup.ros.executor_tianyi.nodes[0].subscriptions[0][2]
    assert new_callback is not old_callback
    new_callback(types.SimpleNamespace(data=True))
    wait_info(card, lambda item: not item["posture_problem"])
    send(card, command(3))
    wait_info(card, lambda item: item["counts"]["accepted"] == 2)


def test_old_motion_callback_is_rejected_by_subscription_generation(process_setup):
    card = process_setup.create()
    old_callback = process_setup.ros.executor_core.nodes[0].subscriptions[0][2]
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    time.sleep(0.005)
    old_callback(types.SimpleNamespace(data=json.dumps(command(100))))
    time.sleep(0.06)
    assert card.dispatch("info", {})["counts"]["received"] == 1
    new_callback = process_setup.ros.executor_core.nodes[0].subscriptions[0][2]
    new_callback(types.SimpleNamespace(data=json.dumps(command(2))))
    wait_info(card, lambda item: item["counts"]["accepted"] == 2)


@pytest.mark.parametrize("action,args", [("start", {"input_topic": "/actucore/navi/cmd"}), ("config", {})])
def test_idempotent_mutation_confirms_stop_before_clearing_pending_zero(
        process_setup, monkeypatch, action, args):
    card = process_setup.create()
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    original_flush = card._outbox.flush
    monkeypatch.setattr(card._outbox, "flush", lambda channel: 0)
    send(card, command(2, [0] * 6))
    send(card, command(3))
    assert card._outbox.info()["pending_zero"]
    result = card.dispatch(action, args)
    assert result["state"] == "running"
    assert result["output"] == [0] * 6
    assert stats(result)["confirmed_stops"] == 1
    assert stats(result)["stop_reason"] == "explicit_stop"
    assert result["counts"]["accepted"] == 1
    monkeypatch.setattr(card._outbox, "flush", original_flush)
    time.sleep(0.005)
    send(card, command(4))
    resumed = wait_info(card, lambda item: item["counts"]["accepted"] == 2)
    assert stats(resumed)["action_starts"] == 2


@pytest.mark.parametrize("config", [
    {"min_vx": float("nan")}, {"min_vx": float("inf")},
    {"min_vx": -0.01}, {"min_vx": 0.31},
    {"linear_acceleration": 0}, {"angular_acceleration": -1},
    {"linear_acceleration": "0.3"}, {"angular_acceleration": True},
    {"speed_preset": "turbo"}, {"speed_preset": False},
    {"dry_run": 1}, {"rotate_only": "false"}, {"require_standing": None},
])
def test_invalid_config_does_not_revoke_active_process_or_advance_epoch(process_setup, config):
    card = process_setup.create()
    send(card, command())
    before = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    process, epoch = card._process, card._epoch
    result = card.dispatch("config", config)
    assert result["state"] == "error"
    assert card._process is process and process.poll() is None
    assert card._epoch == epoch and card._outbox.info()["active"]
    current = card.dispatch("info", {})
    assert current["state"] == "running"
    assert current["backend"]["action_id"] == before["backend"]["action_id"]
    assert stats(current)["confirmed_stops"] == 0
    send(card, command(2))
    after = wait_info(card, lambda item: item["counts"]["accepted"] == 2)
    assert stats(after)["action_starts"] == 1 and stats(after)["confirmed_stops"] == 0


def test_acceleration_configuration_survives_control_process_recreation(process_setup):
    card = process_setup.create(start=False)
    updated = card.dispatch("config", {"linear_acceleration": .2, "angular_acceleration": 1.5})
    assert updated["ok"] and updated["acceleration_limits"] == {
        "linear_m_s2": .2, "angular_rad_s2": 1.5}
    assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
    active = card.dispatch("info", {})
    assert active["linear_acceleration"] == .2 and active["angular_acceleration"] == 1.5
    changed = card.dispatch("config", {"angular_acceleration": 2.0})
    assert changed["ok"] and changed["linear_acceleration"] == .2
    assert card.stop()["state"] == "idle"
    assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
    restarted = card.dispatch("info", {})
    assert restarted["linear_acceleration"] == .2 and restarted["angular_acceleration"] == 2.0


def test_fast_speed_preset_reaches_native_worker_and_survives_restart(process_setup):
    card = process_setup.create(start=False)
    configured = card.dispatch("config", {"speed_preset": "fast"})
    assert configured["ok"] and configured["vx_limit"] == 0.5
    started = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert started["state"] == "running" and started["speed_preset"] == "fast"
    time.sleep(0.005)
    send(card, command(values=[0.4, 0, 0, 0, 0, 0.2]))
    active = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert active["last"]["requested"][0] == 0.4
    assert active["backend"]["state"] == "active"
    assert card.stop()["state"] == "idle"
    restarted = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert restarted["state"] == "running"
    assert restarted["speed_preset"] == "fast" and restarted["vx_limit"] == 0.5
    assert restarted["control_interface"]["limits"]["upper"][0] == 0.5


def test_killing_only_control_child_does_not_confirm_sdk_group_handover(process_setup, monkeypatch):
    card = process_setup.create()
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    child = card._process
    killpg = process_setup.module.os.killpg

    def denied_group(group, sig):
        if group == child.pid:
            raise PermissionError(errno.EPERM, "group termination not permitted")
        return killpg(group, sig)

    with monkeypatch.context() as patch:
        patch.setattr(process_setup.module.os, "killpg", denied_group)
        card._mark_fault("test unconfirmed native process group")
        child.wait(timeout=2)  # The individual child.kill fallback did work.
        card._unsafe_until = time.monotonic() - 1
        assert card.pause_for_explicit_command("nav.move_to") is False
        assert card.stop()["state"] == "error"
        assert card._process is child
    # Restore real group termination before the fixture performs final cleanup.


def test_dry_run_child_never_launches_the_sdk_binary(process_setup, tmp_path):
    card = process_setup.create(dry_run=True, sdk_binary=str(tmp_path / "not-a-real-sdk"))
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    assert info["counts"]["dry_run_commands"] == 1
    assert not info["backend"]["connected"]
    assert info["backend"]["process_id"] is None


@pytest.mark.parametrize("mode", ["cancel_failure", "ownership_failure"])
def test_backend_fault_cannot_acknowledge_unconfirmed_handover(process_setup, mode):
    card = process_setup.create(sdk_host=mode)
    send(card, command())
    if mode == "cancel_failure":
        wait_info(card, lambda item: item["counts"]["accepted"] == 1)
        assert card.dispatch("pause", {})["state"] == "error"
    else:
        wait_info(card, lambda item: item["state"] == "paused")
    assert card.pause_for_explicit_command("nav.move_to") is False
    assert not card.dispatch("info", {})["yielded_to_explicit_command"]


def test_control_channel_eof_stops_and_reaps_native_worker(process_setup):
    card = process_setup.create()
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    native_pid = info["backend"]["process_id"]
    child = card._process
    card._control_socket.shutdown(socket.SHUT_RDWR)
    card._control_socket.close()
    assert child.wait(timeout=3) == 0
    assert not process_alive(native_pid)


def test_dead_control_worker_blocks_handover_and_never_restarts_itself(process_setup):
    card = process_setup.create()
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    native_pid, child = info["backend"]["process_id"], card._process
    child.kill()
    child.wait(timeout=2)
    assert card.pause_for_explicit_command("nav.move_to") is False
    assert card.dispatch("resume", {})["state"] == "error"
    assert card._process is child and child.poll() is not None
    deadline = time.monotonic() + 2
    while process_alive(native_pid) and time.monotonic() < deadline:
        time.sleep(0.01)
    assert not process_alive(native_pid)


def test_stop_confirms_idle_and_reaps_both_processes(process_setup):
    card = process_setup.create()
    send(card, command())
    info = wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    native_pid, child = info["backend"]["process_id"], card._process
    assert card.stop()["state"] == "idle"
    assert child.poll() is not None
    assert not process_alive(native_pid)
    assert not process_setup.ros.executor_core.nodes


def test_outbox_backpressure_keeps_latest_motion_and_priority_zero(process_setup):
    outbox = process_setup.module._ControlOutbox()
    outbox.activate(1, "test-session", 3, True)
    outbox.put_motion(json.dumps(command()), 1)
    outbox.put_motion(json.dumps(command(2, [0] * 6)), 1)
    outbox.put_motion(json.dumps(command(3)), 1)

    class Channel:
        blocked = True

        def __init__(self):
            self.packets = []

        def send(self, packet):
            if self.blocked:
                raise BlockingIOError(errno.EAGAIN, "outbox full")
            self.packets.append(json.loads(packet))
            return len(packet)

    channel = Channel()
    assert outbox.flush(channel) == 0
    info = outbox.info()
    assert info["pending_zero"] and info["pending_motion"] and info["pending"] == 2
    channel.blocked = False
    assert outbox.flush(channel) == 2
    assert [json.loads(packet["data"])["seq"] for packet in channel.packets] == [2, 3]
    assert all(packet["session"] == "test-session" and packet["epoch"] == 3
               for packet in channel.packets)
    assert outbox.info()["pending"] == 0



def test_turn_limit_reaches_process_and_legacy_compensation_cannot_be_enabled(process_setup):
    card = process_setup.create()
    send(card, command())
    wait_info(card, lambda item: item["counts"]["accepted"] == 1)
    result = card.dispatch("config", {"wz_limit": 0.6, "yaw_latency_gain": 1.0})
    assert result.get("ok"), result
    info = card.dispatch("info", {})
    assert info["wz_limit"] == 0.6 and "yaw_latency_gain" not in info
    assert card.dispatch("config", {"yaw_latency_gain": 9})["ok"]
    assert "yaw_latency_gain" not in card.dispatch("info", {})
    tool = card.get_tool()
    assert "yaw_latency_gain" not in tool["configSchema"]["properties"]
    assert "yaw_latency_gain" not in tool["inputSchema"]["properties"]
