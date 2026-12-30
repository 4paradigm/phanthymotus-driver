"""Regression tests for safety findings from the PR #1013 review.

These are ROS-free contract tests. They intentionally exercise the same callbacks
used by the live bridge so safety gates fail closed before hardware publication.
"""

from __future__ import annotations

import importlib.util
import json
import sys
import threading
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

TESTS_DIR = Path(__file__).resolve().parent
if str(TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(TESTS_DIR))
import test_arm_servo as T  # noqa: E402


@pytest.fixture
def ros_stubs(monkeypatch):
    T._FakeNode.instances.clear()
    for name, mod in T._ros_stub_modules().items():
        monkeypatch.setitem(sys.modules, name, mod)
    yield
    T._FakeNode.instances.clear()


def _status(pos=0.0, *, ids=None, overrides=None):
    ids = ids or list(range(11, 18)) + list(range(21, 28))
    overrides = overrides or {}
    return SimpleNamespace(status=[
        SimpleNamespace(name=mid, pos=overrides.get(mid, pos), error=0) for mid in ids
    ])


def _power_ok():
    return SimpleNamespace(
        is_estop=SimpleNamespace(data=False),
        is_remote_estop=SimpleNamespace(data=False),
        is_power_on=SimpleNamespace(data=True),
    )


def _live_plugin(sim_ms):
    ros2 = T._fake_ros2()
    plugin = T.arm_servo_mod.TianyiArmServoPlugin({"arm_speed": 0.5, "dry_run": False}, "tianyi", ros2)
    assert plugin.dispatch("start", {"input_topic": "/actucore/ik/cmd"})["state"] == "running"
    sub = next(n for n in T._FakeNode.instances if n.name == "tianyi2_arm_servo_sub")
    pub = next(n for n in T._FakeNode.instances if n.name == "tianyi2_arm_servo_pub")
    on_msg = sub.subscriptions[0][2]
    arm_pub = pub.publishers[0]
    plugin._sink._clock = lambda: sim_ms[0]

    def send(values, seq):
        msg = T._FakeString()
        msg.data = json.dumps(T._control_msg(values, seq=seq))
        on_msg(msg)
        return plugin._last_outcome

    return plugin, arm_pub, send


def test_watchdog_hold_rebases_sink_baseline_before_resume(ros_stubs):
    sim = [10_000]
    plugin, arm_pub, send = _live_plugin(sim)
    plugin._on_arm_status(_status(0.002))
    plugin._on_power_status(_power_ok())
    assert send([0.010] * 14, 1)["verdict"] == "applied"

    sim[0] += 350
    plugin._tick()
    assert arm_pub.sent[-1].cmds[0].pos == pytest.approx(0.002)
    assert plugin.dispatch("info", {})["awaiting_rebase"] is True

    # The next live command must rebase to measured 0.002, not slew from stale target 0.010.
    outcome = send([0.010 + 0.0165] * 14, 2)
    assert outcome["verdict"] in ("applied", "clamped")
    step = arm_pub.sent[-1].cmds[0].pos - 0.002
    assert step <= plugin._descriptor_raw["limits"]["max_delta_per_step"][0] + 1e-9
    assert plugin.dispatch("info", {})["awaiting_rebase"] is False
    plugin.stop()


def test_hold_failure_invalidates_baseline_so_next_live_frame_waits_for_rebase(ros_stubs):
    sim = [10_000]
    plugin, arm_pub, send = _live_plugin(sim)
    plugin._on_arm_status(_status(0.002))
    plugin._on_power_status(_power_ok())
    assert send([0.010] * 14, 1)["verdict"] == "applied"
    # A complete pose is no longer fresh, so the watchdog cannot anchor a hold.
    plugin._arm_status_mono -= T.arm_servo_mod.STATUS_MAX_AGE_S + 1.0
    plugin._arm_pos_mono = {
        mid: ts - (T.arm_servo_mod.STATUS_MAX_AGE_S + 1.0)
        for mid, ts in plugin._arm_pos_mono.items()
    }
    sim[0] += 350
    plugin._tick()
    assert len(arm_pub.sent) == 1
    assert plugin.dispatch("info", {})["awaiting_rebase"] is True
    # A live frame while telemetry is stale must not be admitted against the old baseline.
    stale_outcome = send([0.030] * 14, 2)
    assert stale_outcome["verdict"] == "aborted"
    assert len(arm_pub.sent) == 1
    # Fresh complete feedback permits an explicit rebase before the next command.
    plugin._on_arm_status(_status(0.002))
    resumed = send([0.030] * 14, 3)
    assert resumed["verdict"] in ("applied", "clamped")
    assert len(arm_pub.sent) == 2
    assert arm_pub.sent[-1].cmds[0].pos - 0.002 <= plugin._descriptor_raw["limits"]["max_delta_per_step"][0] + 1e-9
    assert plugin.dispatch("info", {})["awaiting_rebase"] is False
    plugin.stop()


def test_partial_arm_status_never_rebases_to_stale_positions(ros_stubs):
    sim = [10_000]
    plugin, arm_pub, send = _live_plugin(sim)
    plugin._on_arm_status(_status(0.0))
    plugin._on_power_status(_power_ok())
    assert send([0.010] * 14, 1)["verdict"] == "applied"
    assert plugin.dispatch("pause", {})["state"] == "paused"

    # Pretend the left arm's last sample is old while the right arm keeps reporting.
    for mid in range(11, 18):
        plugin._arm_pos_mono[mid] -= T.arm_servo_mod.STATUS_MAX_AGE_S + 1.0
    plugin._on_arm_status(_status(0.0, ids=list(range(21, 28))))
    assert plugin._fresh_measured_arm_pose() is None
    problem = plugin._safety_problem(require_fresh=True)
    assert "/arm/status" in problem and "11" in problem
    resume = plugin.dispatch("resume", {})
    assert resume["state"] == "error"
    assert len(arm_pub.sent) == 2  # first command + pause hold only
    plugin.stop()


def test_non_finite_arm_position_does_not_keep_an_old_value_fresh(ros_stubs):
    sim = [10_000]
    plugin, _arm_pub, _send = _live_plugin(sim)
    plugin._on_arm_status(_status(0.0))
    plugin._on_power_status(_power_ok())
    plugin._on_arm_status(_status(0.0, overrides={11: float("nan")}))
    assert 11 not in plugin._arm_pos
    assert plugin._fresh_measured_arm_pose() is None
    assert "11" in plugin._safety_problem(require_fresh=True)
    plugin.stop()


def test_running_tick_republishes_stale_urdf_without_another_info_call(ros_stubs):
    sim = [10_000]
    plugin, _arm_pub, _send = _live_plugin(sim)
    urdf_node = next(n for n in T._FakeNode.instances if n.name == "tianyi2_arm_servo_urdf")
    publisher = urdf_node.publishers[0]
    assert len(publisher.sent) == 1
    plugin._urdf_pub._last_publish_mono -= 6.0  # simulate elapsed refresh interval after bridge restart
    plugin._tick()  # periodic ROS timer entry point, no MCP info/start call
    assert len(publisher.sent) == 2
    plugin._tick()
    assert len(publisher.sent) == 2  # throttled by republish_if_stale
    plugin.stop()


def _load_main(monkeypatch):
    if "cv2" not in sys.modules:
        monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    ext_stub = types.ModuleType("ext_devices")
    ext_stub.DEFAULT_SENDER_PATH = ""
    ext_stub.DEFAULT_SENDER_PORT = 0
    ext_stub.probe_remote_host = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "ext_devices", ext_stub)
    if "mcp" not in sys.modules:
        monkeypatch.setitem(sys.modules, "mcp", types.ModuleType("mcp"))
        monkeypatch.setitem(sys.modules, "mcp.server", types.ModuleType("mcp.server"))
        mcp_fast = types.ModuleType("mcp.server.fastmcp")
        mcp_fast.FastMCP = object
        monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", mcp_fast)
    ctx = types.ModuleType("rclpy.context")
    ctx.Context = object
    monkeypatch.setitem(sys.modules, "rclpy.context", ctx)
    sys.modules["rclpy"].Context = object
    executors = types.ModuleType("rclpy.executors")
    executors.MultiThreadedExecutor = object
    monkeypatch.setitem(sys.modules, "rclpy.executors", executors)
    bridge = types.ModuleType("bridge_integration")
    bridge.enable = lambda *a, **kw: None
    monkeypatch.setitem(sys.modules, "bridge_integration", bridge)
    slam = types.ModuleType("slamtec_client")
    slam.SlamtecClient = object
    monkeypatch.setitem(sys.modules, "slamtec_client", slam)
    for name in ("fastapi", "uvicorn", "starlette", "starlette.applications", "starlette.routing", "starlette.responses"):
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for attr in ("FastAPI", "Starlette", "Route", "JSONResponse"):
                setattr(mod, attr, object)
            monkeypatch.setitem(sys.modules, name, mod)
    spec = importlib.util.spec_from_file_location("tianyi_main_safety_regressions", T.TIANYI_DIR / "main.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _Recorder:
    def __init__(self, name):
        self.name = name
        self.calls = []

    def get_tool(self):
        return {"name": self.name, "type": "actuator"}

    def dispatch(self, action, args):
        self.calls.append((action, dict(args)))
        return {"state": "ok"}

    def is_active(self):
        return False


def _bundle(main_mod):
    bundle = object.__new__(main_mod.TianyiDeviceBundle)
    bundle._loco_servo = None
    bundle._base_owner = ""
    bundle._arm_owner = ""
    bundle._arm_command_lock = threading.RLock()
    bundle._hand_command_lock = threading.RLock()
    bundle._head_command_lock = threading.RLock()
    bundle._head_servo = None
    bundle._head_gesture = None
    bundle._head_motions_for = None
    return bundle


def test_salute_guard_uses_effective_salute_side(monkeypatch, ros_stubs):
    main_mod = _load_main(monkeypatch)
    bundle = _bundle(main_mod)
    bundle._arm_servo = None
    bundle._arm = None
    bundle._servo = SimpleNamespace(reserves_arms_and_hands=lambda: False)
    bundle._eef_grasp = SimpleNamespace(
        is_holding=lambda side: side in ("right", "both"), held_sides=lambda: ["right"]
    )
    gesture = _Recorder("arm_gesture")
    bundle._arm_gesture = gesture
    bundle._plugins = [gesture]
    bundle._started_plugins = {gesture}

    blocked = bundle.dispatch(
        "arm_gesture", {"action": "salute", "side": "left", "salute_side": "right"}
    )
    assert blocked["state"] == "error" and blocked["owner"] == "eef_grasp"
    assert gesture.calls == []
    # Legacy direct callers may still provide only `side`; their actual side is checked too.
    legacy = bundle.dispatch("arm_gesture", {"action": "salute", "side": "right"})
    assert legacy["state"] == "error" and gesture.calls == []
    allowed = bundle.dispatch("arm_gesture", {"action": "salute", "side": "right", "salute_side": "left"})
    assert allowed["state"] == "ok" and gesture.calls[-1][0] == "salute"


def test_active_26dof_servo_blocks_arm_and_gesture_motion(monkeypatch, ros_stubs):
    main_mod = _load_main(monkeypatch)
    bundle = _bundle(main_mod)
    bundle._arm_servo = None  # rollback configuration must still protect servo
    bundle._eef_grasp = None
    bundle._arm = _Recorder("arm")
    bundle._arm_gesture = _Recorder("arm_gesture")
    bundle._servo = SimpleNamespace(reserves_arms_and_hands=lambda: True)
    bundle._plugins = [bundle._arm, bundle._arm_gesture]
    bundle._started_plugins = set(bundle._plugins)

    arm = bundle.dispatch("arm", {"action": "move_pos"})
    gesture = bundle.dispatch("arm_gesture", {"action": "salute", "salute_side": "left"})
    assert arm["state"] == "error" and arm["owner"] == "servo"
    assert gesture["state"] == "error" and gesture["owner"] == "servo"
    assert bundle._arm.calls == [] and bundle._arm_gesture.calls == []
    # Explicit stop/cancel stay reachable while the stream is active.
    assert bundle.dispatch("arm", {"action": "stop"})["state"] == "ok"
    assert bundle.dispatch("arm_gesture", {"action": "cancel"})["state"] == "ok"
