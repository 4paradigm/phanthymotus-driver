"""Offline checks for the L20 pose-skeleton servo card.

No CAN bus, ROS node or hand is involved. The pose payload is built by hand
and the controller is injected.
"""

from __future__ import annotations

import json
import sys
import threading
import time
from types import SimpleNamespace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "linkerhand" / "l20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))

from common.vendor_runtime import DriverBundle, load_config  # noqa: E402
from hand_device import build_plugins  # noqa: E402
import servo as servo_module  # noqa: E402
from servo import (ServoPlugin, clamp_step, flexions_from_landmarks,  # noqa: E402
                   target_from_flexions)

OPEN = [255, 255, 255, 255, 255, 70, 200, 132, 55, 0,
        255, 255, 255, 255, 255, 255, 255, 255, 255, 255]
FIST = [110, 0, 0, 0, 0, 140, 193, 158, 128, 91,
        255, 255, 255, 255, 255, 119, 0, 0, 0, 0]

HAND_NAMES = (
    "wrist", "thumb_cmc", "thumb_mcp", "thumb_ip", "thumb_tip",
    "index_mcp", "index_pip", "index_dip", "index_tip",
    "middle_mcp", "middle_pip", "middle_dip", "middle_tip",
    "ring_mcp", "ring_pip", "ring_dip", "ring_tip",
    "pinky_mcp", "pinky_pip", "pinky_dip", "pinky_tip",
)
KEYPOINT_NAMES = ([f"body_{i}" for i in range(17)] +
                  [f"left_hand_{n}" for n in HAND_NAMES] +
                  [f"right_hand_{n}" for n in HAND_NAMES])


def hand_points(curled: bool) -> list:
    """21 plausible keypoints: open is straight, curled folds the fingertips."""
    points = [[0.0, 0.0, 1.0] for _ in range(21)]
    points[0] = [0.0, 0.0, 1.0]
    points[5] = [1.0, 0.0, 1.0]
    points[9] = [2.0, 0.0, 1.0]
    points[13] = [3.0, 0.0, 1.0]
    points[17] = [4.0, 0.0, 1.0]
    # thumb
    points[1] = [0.0, 1.0, 1.0]
    points[2] = [0.0, 2.0, 1.0]
    points[3] = [0.0, 2.8, 1.0]
    points[4] = [0.2, 3.4, 1.0] if not curled else [1.0, -0.4, 1.0]
    for base, x in ((5, 1.0), (9, 2.0), (13, 3.0), (17, 4.0)):
        points[base] = [x, 0.0, 1.0]
        points[base + 1] = [x, -1.0, 1.0]
        points[base + 2] = [x, -0.8 if curled else -2.0, 1.0]
        points[base + 3] = [x, -0.4 if curled else -3.0, 1.0]
    return points


def pose_payload(*, side="right", curled=False, timestamp=None,
                 left_visible=False, right_visible=True, person_id=1,
                 persons=None):
    left = hand_points(curled) if left_visible else [[0.0, 0.0, 0.0]] * 21
    right = hand_points(curled) if right_visible else [[0.0, 0.0, 0.0]] * 21
    if side == "left":
        left, right = hand_points(curled), [[0.0, 0.0, 0.0]] * 21
    body = [[0.0, 0.0, 1.0] for _ in range(17)]
    person = {
        "id": person_id,
        "keypoints": body + left + right,
        "score": 0.9,
        "bbox": [0, 0, 640, 480],
    }
    return {
        "timestamp": time.time() if timestamp is None else timestamp,
        "count": 1 if persons is None else len(persons),
        "image_size": [640, 480],
        "keypoint_names": KEYPOINT_NAMES,
        "persons": [person] if persons is None else persons,
    }


class FakeClient:
    def __init__(self):
        self.positions = list(OPEN)
        self.writes = []
        self.currents = []
        self.speeds = []

    def get_positions_vector(self):
        return list(self.positions)

    def set_joint_positions(self, values):
        self.writes.append(list(values))
        self.positions = list(values)

    def set_currents(self, values):
        self.currents.append(list(values))

    def set_speeds(self, values):
        self.speeds.append(list(values))


class FakeController:
    def __init__(self, client):
        self._client = client

    def get(self):
        return self._client


class FakeHand:
    def __init__(self, sides=None):
        self._bus_lock = threading.RLock()
        self.sides = sides or {"right": "can0"}
        self.client = FakeClient()
        self.controller = FakeController(self.client)

    def _discover(self):
        return dict(self.sides)

    def get_controller_for_side(self, side, channel):
        return self.controller


def make_plugin(sides=None, **changes):
    cfg = {
        "right_open_pose": OPEN, "right_fist_pose": FIST,
        "left_open_pose": OPEN, "left_fist_pose": FIST,
        "speed": 85, "torque": 120, "max_hz": 10, "max_step": 32,
        "watchdog_ms": 600, "max_obs_age_ms": 500,
        "min_hand_visibility": 0.3,
        "fist_reference": 0.6, "thumb_flexion_gain": 1.0,
        "thumb_motion_limit": 1.0, "thumb_from_landmarks": False,
    }
    cfg.update(changes)
    if cfg.get("mapping_mode") in ("calibrated", "kinematic"):
        cfg.setdefault("calibration_verified", True)
    if cfg.get("mapping_mode") == "kinematic":
        cfg.setdefault("right_urdf_verified", True)
    return ServoPlugin(FakeHand(sides), cfg, global_config={"can_channel": "can0"})


def expire_sink(stream, ms=2000):
    sink = stream["sink"]
    sink._active = True
    sink._last_apply_ms = int(time.monotonic() * 1000) - ms


@pytest.fixture(autouse=True)
def no_can_ownership(monkeypatch):
    monkeypatch.setattr(servo_module, "claim_motion", lambda *a, **k: None)
    monkeypatch.setattr(servo_module, "release_motion", lambda *a, **k: None)
    monkeypatch.setattr(servo_module, "verify_hand_connection", lambda *a, **k: None)


def start(plugin, topic="/camera/poses/skeleton", **args):
    plugin._subscribe = lambda *_args, **_kwargs: None
    result = plugin.dispatch("start", {"instance_id": "card1",
                                       "input_topic": topic, **args})
    assert result["state"] == "armed", result
    return result


# ── registration and mapping ────────────────────────────────────────────────

def test_card_is_registered_with_pose2d_input():
    full = load_config(DRIVER / "config.yaml")
    tools = {item["name"]: item for item in
             DriverBundle(build_plugins(full, "", None)).get_all_tools()}
    assert "servo" in tools
    tool = tools["servo"]
    assert tool["type"] == "actuator"
    assert tool["topic_in"][0]["format"] == "sensor/pose2d"
    assert tool["inputSchema"]["x-is-dangerous"] is True
    enum = tool["inputSchema"]["properties"]["action"]["enum"]
    assert {"start", "resume", "pause", "stop", "info", "config"} <= set(enum)


def test_canvas_config_preserves_instance_identity_for_multiple_cards():
    import ast

    planner_path = ROOT.parent / "phanthymotus-main/agent-core/src/tool_config.py"
    if not planner_path.is_file():
        pytest.skip("agent-core checkout is not present in the driver repository")
    tree = ast.parse(planner_path.read_text())
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in ("split_config_by_scope", "plan_config_calls")]
    namespace = {}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(planner_path), "exec"), namespace)
    plugin = make_plugin()
    tool = plugin.get_tool()
    for identity, side in (("servo-left", "left"), ("servo-right", "right")):
        calls = namespace["plan_config_calls"](tool, {}, {"bound_side": side, "person_id": 7}, identity)
        assert calls == [({"bound_side": side, "person_id": 7}, {"instance_id": identity})]
        for body, extra in calls:
            result = plugin.dispatch("config", {**body, **extra})
            assert result["instance_id"] == identity
    assert plugin._bindings["servo-left"]["side"] == "left"
    assert plugin._bindings["servo-right"]["side"] == "right"


def test_running_config_replay_is_idempotent_but_rebinding_is_rejected():
    plugin = make_plugin()
    plugin.dispatch("config", {"instance_id": "card-a", "bound_side": "right", "person_id": 1})
    plugin._streams["card-a"] = {"paused": False}
    result = plugin.dispatch("config", {"instance_id": "card-a", "bound_side": "right", "person_id": "1"})
    assert result["state"] == "configured"
    assert plugin._streams["card-a"]["paused"] is False
    with pytest.raises(RuntimeError, match="先停止"):
        plugin.dispatch("config", {"instance_id": "card-a", "bound_side": "left", "person_id": 1})
    with pytest.raises(RuntimeError, match="先停止"):
        plugin.dispatch("config", {"instance_id": "card-a", "bound_side": "right", "person_id": 2})


def test_calibrated_partial_hand_reaches_output_and_loss_keeps_watchdog():
    plugin = make_plugin(mapping_mode="calibrated")
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    payload = pose_payload(curled=True)
    points = [[x*30, y*30, visibility] for x,y,visibility in hand_points(True)]
    points[6][2] = points[7][2] = 0.1
    payload["persons"][0]["keypoints"][38:59] = points
    assert plugin.accept(payload)
    mapping = plugin._streams["card1"]["mapping"]
    assert {1,16}.issubset(mapping["held_indices"])
    assert mapping["reference"] == OPEN
    assert plugin.hand.client.writes[-1][1] == OPEN[1]
    assert plugin.hand.client.writes[-1][16] == OPEN[16]
    count = len(plugin.hand.client.writes)
    stream = plugin._streams["card1"]
    old_time = time.monotonic() - 2
    stream["last_data_monotonic"] = old_time
    stream["last_command_monotonic"] = 0
    payload["persons"][0]["keypoints"][38:59] = [[0,0,0]]*21
    assert not plugin.accept(payload)
    assert stream["last_data_monotonic"] == old_time
    assert len(plugin.hand.client.writes) == count
    expire_sink(stream)
    plugin._on_watchdog()
    assert stream["starved"]
    assert plugin.hand.client.currents[-1] == [0]*5


def test_landmarks_produce_stronger_curl_when_folded():
    open_curl = flexions_from_landmarks(hand_points(False))
    fist_curl = flexions_from_landmarks(hand_points(True))
    assert fist_curl["index"] > open_curl["index"]
    assert fist_curl["pinky"] > open_curl["pinky"]


def test_target_uses_l20_20_vector_and_holds_unmeasured_dofs():
    curl = {name: 1.0 for name in
            ("thumb", "index", "middle", "ring", "pinky")}
    target = target_from_flexions(
        curl, OPEN, FIST, thumb_override=1.0, drive_tips=True,
        drive_yaw=False, thumb_yaw_enabled=False)
    assert len(target) == 20
    for base, tip in zip((0, 1, 2, 3, 4), (15, 16, 17, 18, 19)):
        assert target[base] == FIST[base]
        assert target[tip] == FIST[tip]
    # Yaw and thumb roll are not measured by the vision model.
    assert target[5:10] == OPEN[5:10]
    assert target[10] == OPEN[10]
    assert target[11:15] == OPEN[11:15]


def test_optional_thumb_yaw_stays_off_until_enabled():
    curl = {name: 1.0 for name in
            ("thumb", "index", "middle", "ring", "pinky")}
    off = target_from_flexions(curl, OPEN, FIST, thumb_override=1.0,
                               drive_yaw=True, thumb_yaw_enabled=False)
    on = target_from_flexions(curl, OPEN, FIST, thumb_override=1.0,
                              drive_yaw=True, thumb_yaw_enabled=True)
    assert off[5] == OPEN[5]
    assert on[5] == FIST[5]
    assert off[6:10] == FIST[6:10]      # four-finger yaw can be enabled separately


def test_clamp_step_limits_all_twenty_joints():
    assert clamp_step([0] * 20, [100] * 20, 32) == [32] * 20
    assert clamp_step([100] * 20, [0] * 20, 32) == [68] * 20


# ── stream admission ────────────────────────────────────────────────────────

def test_start_claims_the_discovered_channel_not_the_stale_global_one(monkeypatch):
    captured = {}
    def claim(ctrl, owner, *, config=None):
        captured["channel"] = config["can_channel"]
    monkeypatch.setattr(servo_module, "claim_motion", claim)
    plugin = make_plugin(sides={"right": "can1"})
    plugin.global_config["can_channel"] = "can0"
    plugin._subscribe = lambda *_args, **_kwargs: None
    result = plugin.dispatch("start", {"instance_id": "card1",
        "input_topic": "/camera/poses/skeleton", "bound_side": "right"})
    assert result["state"] == "armed", result
    assert captured["channel"] == "can1"


def test_start_disarms_and_resume_is_the_only_confirmation_gate():
    plugin = make_plugin()
    result = plugin.dispatch("start", {"instance_id": "card1"})
    assert result["state"] == "error" and "input_topic" in result["error"]
    start(plugin)
    assert plugin._streams["card1"]["paused"] is True
    assert plugin.accept(pose_payload()) is False
    with pytest.raises(ValueError, match="confirm_motion"):
        plugin.dispatch("resume", {"instance_id": "card1"})
    assert plugin.dispatch("resume", {"instance_id": "card1",
                                      "confirm_motion": True})["state"] == "running"


def test_config_and_start_work_without_canvas_instance_id():
    plugin = make_plugin()
    configured = plugin.dispatch("config", {"bound_side": "right"})
    assert configured["state"] == "configured"
    assert configured["instance_id"] == "_default"
    plugin._subscribe = lambda *_args, **_kwargs: None
    started = plugin.dispatch("start", {"input_topic": "/camera/poses/skeleton"})
    assert started["state"] == "armed"
    assert "_default" in plugin._streams


def test_legacy_shared_config_replay_cannot_overwrite_multiple_card_bindings():
    plugin = make_plugin()
    for card in ("left-card-a", "left-card-b"):
        plugin.dispatch("config", {"instance_id": card, "bound_side": "left"})
    plugin._streams["left-card-a"] = {"side": "left", "paused": False}
    result = plugin.dispatch("config", {"bound_side": "right"})
    assert result["scope"] == "default"
    assert set(plugin._bindings) == {"left-card-a", "left-card-b"}
    assert all(b["side"] == "left" for b in plugin._bindings.values())
    assert plugin._streams["left-card-a"]["paused"] is False
    assert plugin.dispatch("config", {"instance_id": "left-card-b", "bound_side": "left"})["state"] == "configured"


def test_defaults_do_not_count_as_an_extra_card():
    plugin = make_plugin()
    plugin.dispatch("config", {"bound_side": "right"})
    plugin.dispatch("config", {"instance_id": "one-card", "bound_side": "left"})
    assert plugin._write_instance("") == "one-card"
    assert plugin._binding_for("one-card")["side"] == "left"


def test_start_reuses_binding_saved_without_canvas_instance_id():
    plugin = make_plugin()
    plugin.dispatch("config", {"bound_side": "right"})
    plugin._subscribe = lambda *_args, **_kwargs: None
    result = plugin.dispatch("start", {"instance_id": "canvas-card-id",
                                       "input_topic": "/camera/poses/skeleton"})
    assert result["state"] == "armed", result
    assert result["side"] == "right"
    assert plugin._streams["canvas-card-id"]["side"] == "right"
    assert plugin.dispatch("info", {"instance_id": "canvas-card-id"})["bound_side"] == "right"


def test_accept_writes_clamped_l20_command_from_pose2d():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.accept(pose_payload(curled=True)) is True, plugin._rejects[-5:]
    client = plugin.hand.client
    assert len(client.writes) == 1
    command = client.writes[0]
    assert len(command) == 20
    assert command[1] == OPEN[1] - 32          # index pitch stepped toward fist
    assert command[16] == OPEN[16] - 32        # index tip follows too
    assert command[10] == OPEN[10]             # thumb roll held
    assert plugin._streams["card1"]["target"][1] == FIST[1]


def test_stop_one_instance_preserves_the_other_stream_and_node():
    plugin = make_plugin(sides={"left": "can0", "right": "can0"})
    plugin._subscribe = lambda *_args, **_kwargs: None
    for instance, side in (("a", "left"), ("b", "right")):
        plugin.dispatch("config", {"instance_id": instance, "bound_side": side})
        assert plugin.dispatch("start", {"instance_id": instance,
            "input_topic": f"/camera/{instance}"})["state"] == "armed"
        plugin.dispatch("resume", {"instance_id": instance, "confirm_motion": True})
    class Node:
        def __init__(self): self.destroyed = False
        def destroy_node(self): self.destroyed = True
    a, b = Node(), Node()
    plugin._nodes = {"a": a, "b": b}
    plugin._topics = {"a": "/camera/a", "b": "/camera/b"}
    result = plugin.dispatch("stop", {"instance_id": "a"})
    assert result["state"] == "idle" and result["instance_id"] == "a"
    assert set(plugin._streams) == {"b"}
    assert set(plugin._nodes) == {"b"} and plugin._topics == {"b": "/camera/b"}
    assert a.destroyed and not b.destroyed


def test_timeout_in_one_instance_does_not_stop_the_other():
    plugin = make_plugin(max_can_timeouts=1)
    class TimeoutClient(FakeClient):
        def get_positions_vector(self):
            raise TimeoutError("no feedback")
    timeout, healthy = FakeController(TimeoutClient()), FakeController(FakeClient())
    plugin._controllers = {"a": timeout, "b": healthy}
    now = time.monotonic()
    plugin._streams = {
        "a": {"side": "right", "paused": False, "starved": False,
              "target": list(OPEN), "last_data_monotonic": now,
              "last_command_monotonic": 0, "can_timeouts": 0},
        "b": {"side": "right", "paused": False, "starved": False,
              "target": list(FIST), "last_data_monotonic": now,
              "last_command_monotonic": 0, "can_timeouts": 0,
              "commands": 0},
    }
    plugin._control_tick()
    assert set(plugin._streams) == {"b"}
    assert plugin._streams["b"]["can_timeouts"] == 0
    assert healthy.get().writes


def test_stop_blocks_an_inflight_callback_and_it_cannot_write_after_stop():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    stream = plugin._streams["card1"]
    lock = stream["command_lock"]
    lock.acquire()
    before = len(plugin.hand.client.writes)
    errors = []

    def callback():
        try:
            plugin.accept(pose_payload(curled=True), "card1")
        except Exception as exc:  # noqa: BLE001
            errors.append(exc)

    thread = threading.Thread(target=callback)
    thread.start()
    time.sleep(.05)
    stopper = threading.Thread(
        target=lambda: plugin.dispatch("stop", {"instance_id": "card1"}))
    stopper.start()
    time.sleep(.05)
    lock.release()
    thread.join(2)
    stopper.join(2)
    assert not thread.is_alive() and not stopper.is_alive()
    assert not errors
    assert "card1" not in plugin._streams
    assert len(plugin.hand.client.writes) == before


def test_each_subscription_accepts_only_its_own_instance():
    plugin = make_plugin()
    plugin._subscribe = lambda *_args, **_kwargs: None
    for instance in ("a", "b"):
        plugin.dispatch("config", {"instance_id": instance, "bound_side": "right"})
        assert plugin.dispatch("start", {"instance_id": instance,
            "input_topic": f"/camera/{instance}"})["state"] == "armed"
        plugin.dispatch("resume", {"instance_id": instance, "confirm_motion": True})
    payload = pose_payload(side="right")
    message = SimpleNamespace(data=json.dumps(payload))
    plugin._on_message(message, "a")
    assert plugin._streams["a"]["commands"] == 1
    assert plugin._streams["b"]["commands"] == 0


def test_descriptor_pins_reserved_slots_and_sink_rejects_them():
    from common.control import ControlSink, Verdict, parse_descriptor
    plugin = make_plugin()
    descriptor = plugin._descriptor
    assert descriptor.lower[11:15] == (0.0,) * 4
    assert descriptor.upper[11:15] == (0.0,) * 4
    applied = []
    sink = ControlSink(descriptor, lambda values, gripper: applied.append(values))
    values = [128.0] * 20
    values[12] = 1.0
    outcome = sink.submit({"schema": "motus.control/1", "mode": "joint_position",
        "dof": 20, "seq": 1, "stamp_ms": int(time.time() * 1000),
        "obs_stamp_ms": int(time.time() * 1000), "ttl_ms": 200,
        "source": "test", "values": values})
    assert outcome.verdict == Verdict.REJECTED
    assert not applied


def test_model_modes_require_verified_calibration_assets():
    with pytest.raises(ValueError, match="calibration_verified"):
        make_plugin(mapping_mode="calibrated", calibration_verified=False)


def test_pose2d_without_capture_timestamp_is_rejected_without_motion():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    payload = pose_payload()
    payload.pop("timestamp")
    before = len(plugin.hand.client.writes)
    assert plugin.accept(payload) is False
    assert len(plugin.hand.client.writes) == before
    assert "capture timestamp" in plugin._rejects[-1]


def test_sink_values_are_converted_to_raw_integers_before_can():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.accept(pose_payload(curled=True)) is True
    assert plugin.hand.client.writes
    assert all(type(v) is int and 0 <= v <= 255
               for v in plugin.hand.client.writes[-1])


def test_servo_nodes_are_torn_down_by_instance():
    plugin = make_plugin()
    class Node:
        def __init__(self, name):
            self.name = name
            self.destroyed = False
        def destroy_node(self):
            self.destroyed = True
    class Executor:
        def __init__(self):
            self.removed = []
        def remove_node(self, node):
            self.removed.append(node.name)
    plugin._ros2 = type("Ros", (), {"executor_core": Executor()})()
    a, b = Node("a"), Node("b")
    plugin._nodes = {"a": a, "b": b}
    plugin._topics = {"a": "/old", "b": "/new"}
    plugin._close_node("a")
    assert set(plugin._nodes) == {"b"}
    assert plugin._topics == {"b": "/new"}
    assert a.destroyed and not b.destroyed
    assert plugin._ros2.executor_core.removed == ["a"]


def test_wrong_side_old_data_and_absent_hand_are_rejected():
    plugin = make_plugin(handedness_fallback=False)
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    client = plugin.hand.client
    assert plugin.accept(pose_payload(side="left")) is False
    assert plugin.accept(pose_payload(timestamp=time.time() - 10)) is False
    assert plugin.accept(pose_payload(right_visible=False)) is False
    assert len(client.writes) == 0


def test_single_opposite_hand_is_used_as_handedness_fallback():
    plugin = make_plugin(handedness_fallback=True)  # explicit optional cross-hand fallback
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.accept(pose_payload(side="left")) is True, plugin._rejects[-5:]
    assert plugin._streams["card1"]["handedness_fallback"] is True
    assert plugin.dispatch("info", {"instance_id": "card1"})["handedness_fallback"] is True
    # The absent block must never be used: no hands at all still rejects.
    assert plugin.accept(pose_payload(left_visible=False, right_visible=False)) is False


def test_single_can_timeout_keeps_session_and_retries():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    client = plugin.hand.client
    original = client.get_positions_vector
    calls = {"n": 0}

    def flaky():
        calls["n"] += 1
        if calls["n"] == 1:
            raise TimeoutError("missing 0x41 reply")
        return original()

    client.get_positions_vector = flaky
    assert plugin.accept(pose_payload(curled=True)) is False
    assert "card1" in plugin._streams
    assert plugin.dispatch("info", {"instance_id": "card1"})["can_timeouts"] == 1
    assert plugin.accept(pose_payload(curled=True)) is True, plugin._rejects[-5:]
    assert plugin._streams["card1"]["can_timeouts"] == 0


def test_repeated_can_timeouts_stop_and_release():
    plugin = make_plugin(max_can_timeouts=3)
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})

    def dead():
        raise TimeoutError("missing 0x41 reply")

    plugin.hand.client.get_positions_vector = dead
    assert plugin.accept(pose_payload(curled=True)) is False
    assert plugin.accept(pose_payload(curled=True)) is False
    assert "card1" in plugin._streams
    assert plugin.accept(pose_payload(curled=True)) is False
    assert plugin._streams == {}
    assert plugin.hand.client.currents[-1] == [0] * 5
    assert "连续 3 次位置反馈超时" in plugin._last_error


def test_fresh_sample_survives_throttle_without_tripping_watchdog():
    plugin = make_plugin(max_hz=1)
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    plugin._streams["card1"]["last_command_monotonic"] = time.monotonic() - 2.0
    assert plugin.accept(pose_payload(curled=True)) is True
    stream = plugin._streams["card1"]
    stream["last_data_monotonic"] = time.monotonic() - 2.0
    # Second frame within the 1 Hz command interval is throttled, but it is
    # still fresh data, so the watchdog must not release torque.
    assert plugin.accept(pose_payload(curled=False)) is False
    assert any("throttled" in r for r in plugin._rejects)
    plugin._on_watchdog()
    assert stream.get("starved") is not True


def test_two_people_without_person_id_are_ambiguous():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    p1 = pose_payload()["persons"][0]
    p2 = dict(p1); p2["id"] = 2
    payload = pose_payload(persons=[p1, p2])
    assert plugin.accept(payload) is False
    assert any("multiple" in r for r in plugin._rejects)

    chosen = make_plugin(person_id=2)
    start(chosen)
    chosen.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert chosen.accept(payload) is True, chosen._rejects[-5:]


def test_watchdog_releases_and_fresh_data_recovers():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.accept(pose_payload(curled=True)) is True
    stream = plugin._streams["card1"]
    stream["last_data_monotonic"] = time.monotonic() - 2.0
    expire_sink(stream)
    plugin._on_watchdog()
    assert stream["starved"] is True
    assert stream["paused"] is True
    assert plugin.hand.client.currents[-1] == [0] * 5
    # A watchdog release requires a fresh explicit resume.
    assert plugin.accept(pose_payload(curled=False)) is False
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    stream["last_command_monotonic"] = 0.0
    assert plugin.accept(pose_payload(curled=False)) is True, plugin._rejects[-5:]
    assert stream["starved"] is False


def test_pause_releases_torque_and_data_is_ignored():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.accept(pose_payload(curled=True)) is True
    assert plugin.dispatch("pause", {"instance_id": "card1"})["state"] == "paused"
    assert plugin.hand.client.currents[-1] == [0] * 5
    assert plugin.accept(pose_payload(curled=True)) is False
    assert plugin.dispatch("resume", {"instance_id": "card1",
                                      "confirm_motion": True})["state"] == "running"


def test_speed_and_current_are_five_per_finger_values():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    assert plugin.hand.client.speeds[-1] == [85] * 5
    assert plugin.hand.client.currents[-1] == [120] * 5


def test_control_tick_fills_gaps_and_skips_stale_or_paused():
    plugin = make_plugin()
    start(plugin)
    plugin.dispatch("resume", {"instance_id": "card1", "confirm_motion": True})
    stream = plugin._streams["card1"]
    client = plugin.hand.client
    stream["target"] = list(OPEN)
    stream["last_data_monotonic"] = time.monotonic()
    stream["last_command_monotonic"] = time.monotonic() - 1.0
    client.positions = [0] * 20
    before = len(client.writes)
    plugin._control_tick()
    assert len(client.writes) == before + 1
    assert all(abs(v - 0) <= 32 for v in client.writes[-1])
    assert stream["last_command_monotonic"] > time.monotonic() - 0.5

    stream["last_data_monotonic"] = time.monotonic() - 5.0
    plugin._control_tick()
    assert len(client.writes) == before + 1

    stream["last_data_monotonic"] = time.monotonic()
    stream["last_command_monotonic"] = time.monotonic() - 1.0
    stream["paused"] = True
    plugin._control_tick()
    assert len(client.writes) == before + 1


def test_staged_step_moves_fingers_before_thumb():
    current = [128] * 20
    target = [128] * 20
    target[1] = 10      # index flexes
    target[5] = 0       # thumb adducts
    out = servo_module.staged_step(current, target, 8, thumb_last=True, stage=True)
    assert out[5] == 128          # thumb held while the finger is in transit
    assert out[1] == 120          # finger stepped toward the target

    current = list(target)
    current[5] = 128
    out = servo_module.staged_step(current, target, 8, thumb_last=True, stage=True)
    assert out[5] == 120          # fingers settled, thumb now moves

    out = servo_module.staged_step([128] * 20, target, 8, thumb_last=True, stage=False)
    assert out[5] == 120          # stage window expired: no more blocking
