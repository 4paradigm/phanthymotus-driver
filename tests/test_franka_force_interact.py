"""Real FR3 managers, wire serialization and ACP, with in-memory devices."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import sys
import threading
import time
import urllib.request
from unittest.mock import Mock

import pytest

from common.vendor_runtime import DriverBundle, make_handler, marked_strings

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "franka/fr3"))
from franka.fr3.force_interact import ForceInteractPlugin, parameters
from franka.fr3.gripper_hardware import GripperSession
from hardware import RobotSession, SessionManager

ADDRESS = "192.0.2.1"
PRESS = dict(robot_ip=ADDRESS, frame="base", axis="-z", timeout_s=20, force_n=10,
             travel_mm=15, speed_mm_s=4, hold_s=1)
TRANSFER = dict(robot_ip=ADDRESS, frame="tool", axis="+x", timeout_s=10)
Q = [0, -.5, 0, -1.5, 0, 1.5, 0]


class Wire:
    def _run(self):
        self._stop.wait()

    def _send_locked(self, command):
        self.sent.put(command.split())

    def snapshot(self):
        sample = super().snapshot()
        if not self.stale:
            sample[self.clock] = time.monotonic_ns()
        return sample

    def finish(self, command, status="succeeded", **kwargs):
        self._accept(json.dumps(dict(event="motion", command_id=command[1],
                                     status=status, **kwargs)))

    def __init__(self, address):
        self.sent = queue.Queue()
        self.stale = False
        super().__init__(address)


class Arm(Wire, RobotSession):
    clock = "captured_ns"

    def update(self, x=0, **kwargs):
        stamp = time.monotonic_ns()
        state = dict(q=Q, dq=[0]*7, q_d=Q, tau_J=[0]*7, robot_mode=1, control_ready=True,
                     rt_kernel=True, sched_fifo=True, captured_ns=stamp, published_ns=stamp,
                     O_F_ext_hat_K=[x, 0, 0, 0, 0, 0],
                     capabilities=["force_interact"])
        self._accept(json.dumps({**state, **kwargs}))


class Hand(Wire, GripperSession):
    clock = "sdk_received_ns"

    def update(self, held, width):
        self._accept(json.dumps(dict(is_grasped=held, width=width, max_width=.08,
                                     control_ready=True, temperature=25,
                                     sdk_received_ns=time.monotonic_ns())))


def feedback(phase="triggered"):
    return dict(phase=phase, normal_n=5, peak_n=6, elapsed_s=.45, depth_mm=0,
                stroke_mm=0, axis_base=[1, 0, 0], baseline_n=[0, 0, 0],
                trigger_ns=time.monotonic_ns())


@pytest.fixture
def rig():
    arms, hands = SessionManager(session_factory=Arm), SessionManager(session_factory=Hand)
    arm = arms.acquire(ADDRESS, "joints")
    hand = hands.acquire(ADDRESS, "gripper")
    arm.update()
    hand.update(True, .025)
    acp = queue.Queue()
    plugin = ForceInteractPlugin({"force_interact": {"enabled": True, "allow_receive": True}},
                                 arms, hands, acp_callback=lambda *a: acp.put(a))
    bundle = DriverBundle([plugin])

    def call(action, **kwargs):
        reply = bundle.dispatch("force_interact", dict(action=action, **kwargs))
        for admitted in marked_strings(reply):
            bundle.action_response_sent(admitted)
        return reply

    try:
        yield call, arm, hand, acp, plugin
    finally:
        plugin.stop()
        arms.close()
        hands.close()


def test_registration_and_opt_in(rig):
    call, arm, _, _, plugin = rig
    spec = plugin.get_tools()[0]
    schema = spec["inputSchema"]
    assert spec["type"] == "actuator" and schema["x-is-dangerous"]
    assert schema["properties"]["robot_ip"]["x-sensitive"]
    assert schema["x-hooks"]["on_interrupt_all"]["action"] == "stopmotion"
    assert len(schema["x-completion"]["actions"]) == 4
    default = ForceInteractPlugin({}, None, None)
    with pytest.raises(RuntimeError, match="disabled"):
        default.dispatch("press", PRESS)
    plugin.receive = False
    with pytest.raises(RuntimeError, match="disabled"):
        call("handover_receive", **TRANSFER, width_mm=25)
    assert call("stop")["state"] == "idle"
    with pytest.raises(RuntimeError):
        call("press", **PRESS)
    assert call("start")["state"] == "ready"
    assert arm.sent.empty()


@pytest.mark.parametrize("key,value", [
    ("force_n", True), ("force_n", 16), ("force_n", float("nan")), ("axis", "Z"),
    ("frame", "world"), ("travel_mm", 31), ("timeout_s", 61), ("hold_s", 0),
    ("speed_mm_s", 12)])
def test_bounds(key, value):
    with pytest.raises(ValueError):
        parameters("press", {**PRESS, key: value})


def test_wipe_axis_and_units():
    with pytest.raises(ValueError):
        parameters("wipe", dict(PRESS, wipe_axis="+z", stroke_mm=10))
    fields, _ = parameters("wipe", dict(PRESS, wipe_axis="-x", stroke_mm=10))
    assert fields == (1, 0, -3, -1, 10, 0, .015, .01, .004, 20)


@pytest.mark.parametrize("mode", ["press", "wipe"])
def test_surface_contact_blocks_gripper_but_allows_stop(rig, mode):
    call, arm, hand, acp, plugin = rig
    call(mode, **dict(PRESS, wipe_axis="+x", stroke_mm=12))
    cmd = arm.sent.get(timeout=1)
    arm._accept_event(dict(event="motion", command_id=cmd[1], status="running"))
    arm.update(force=feedback("work"))
    try:
        assert call("info")["force"]["phase"] == "work"
        assert hand.is_reserved()
        late = plugin.hands.acquire(ADDRESS, "late_reader")
        assert late is hand
        for action in ("set_position", "grasp", "homing"):
            with pytest.raises(RuntimeError, match="reserved"):
                late.command("late_reader", action, width_m=.04)
        assert hand.sent.empty()
        hand.stop_gripper("gripper")
        stop = hand.sent.get(timeout=1)
        assert stop[0] == "STOP"
        hand._accept_event(dict(event="stop", command_id=stop[1], status="stopped"))
        assert hand.is_reserved()
        call("stopmotion")
        assert arm.sent.get(timeout=1) == ["STOP", cmd[1]]
        assert hand.is_reserved()
    finally:
        arm.finish(cmd, "cancelled")
    assert acp.get(timeout=1)[1] == "cancelled"
    assert not hand.is_reserved()
    hand.command("gripper", "set_position", width_m=.04)
    move = hand.sent.get(timeout=1)
    assert move[0] == "MOVE"
    hand.finish(move)


def test_busy_hand_rejects_press_before_arm_submission(rig):
    call, arm, hand, acp, _ = rig
    hand.command("gripper", "homing")
    home = hand.sent.get(timeout=1)
    try:
        call("press", **PRESS)
        assert acp.get(timeout=1)[1] == "error"
        assert arm.sent.empty() and hand.sent.empty()
        assert not arm.is_reserved() and not hand.is_reserved()
    finally:
        hand.finish(home)


def test_contact_reserves_disconnected_hand_and_releases_on_fault(rig):
    call, arm, _, acp, plugin = rig
    plugin.hands.release(ADDRESS, "gripper")
    call("press", **PRESS)
    cmd = arm.sent.get(timeout=1)
    hand = plugin.hands.acquire(ADDRESS, "gripper")
    assert not hand.snapshot()["connected"]
    hand.update(False, .05)
    try:
        with pytest.raises(RuntimeError, match="reserved"):
            hand.command("gripper", "homing")
        assert hand.sent.empty()
    finally:
        arm.finish(cmd, "failed", error="contact lost")
    assert acp.get(timeout=1)[1] == "error"
    assert not hand.is_reserved()


def test_press_progress_reservation_and_completion(rig):
    call, arm, hand, acp, plugin = rig
    plugin.configuration = Mock()
    plugin.configuration.snapshot.return_value = (None, {"left": ADDRESS, "right": "192.0.2.2"}, None, None)
    assert "arm" in plugin.get_tools()[0]["inputSchema"]["properties"]
    reply = call("press", **dict(PRESS, arm="left"))
    cmd = arm.sent.get(timeout=1)
    assert cmd[0] == "FORCE"
    assert list(map(float, cmd[2:])) == [0, 0, -3, 0, 10, 1, .015, 0, .004, 20]
    with pytest.raises(RuntimeError, match="reserved"):
        arm.move("joints", Q)
    with pytest.raises(RuntimeError):
        call("press", **PRESS)
    arm.update(force=feedback("work"))
    assert call("info")["force"]["phase"] == "work"
    arm.finish(cmd, force=feedback("retreat"))
    action_id, status, result = acp.get(timeout=1)
    assert action_id == reply["action_id"] and status == "completed"
    assert result["force"]["peak_n"] == 6
    assert not arm.is_reserved() and not hand.is_reserved()
    assert call("info")["last"]["action_id"] == action_id


@pytest.mark.parametrize("give", [True, False])
def test_handover_both_directions(rig, give):
    call, arm, hand, acp, _ = rig
    hand.update(give, .025 if give else .050)
    mode = "handover_give" if give else "handover_receive"
    reply = call(mode, **TRANSFER, width_mm=25)
    command = arm.sent.get(timeout=1)
    assert command[2] == ("2" if give else "3")
    assert hand.sent.empty()
    with pytest.raises(RuntimeError, match="reserved"):
        hand.command("gripper", "set_position", width_m=.04)
    arm.update(-5)
    arm.finish(command, force=feedback())
    gripping = hand.sent.get(timeout=1)
    assert gripping[0] == ("MOVE" if give else "GRASP")
    assert float(gripping[3]) == pytest.approx(.037 if give else .025)
    if not give:
        assert float(gripping[4]) == 30
    hand.update(not give, .037 if give else .025)
    hand.finish(gripping)
    ident, status, result = acp.get(timeout=1)
    assert status == "completed" and ident == reply["action_id"]
    assert result["is_grasped"] is not give
    assert hand.sent.empty()


@pytest.mark.parametrize("scenario", ["release", "overload", "stale", "cancel", "delayed", "failed"])
def test_no_false_release(rig, scenario):
    call, arm, hand, acp, _ = rig
    call("handover_give", **TRANSFER)
    command = arm.sent.get(timeout=1)
    arm.update(-5)
    trigger = feedback()
    if scenario == "cancel":
        assert call("stopmotion")["state"] == "stopping"
        assert arm.sent.get(timeout=1) == ["STOP", command[1]]
        arm.finish(command, "cancelled")
    elif scenario == "failed":
        arm.finish(command, "failed", error="contact fault")
    else:
        if scenario == "release":
            arm.update(0)
        elif scenario == "overload":
            arm.update(-27)
        elif scenario == "stale":
            arm.stale = True
            arm.update(-5, captured_ns=time.monotonic_ns()-500_000_000)
        elif scenario == "delayed":
            trigger["trigger_ns"] -= 1_000_000_000
        arm.finish(command, force=trigger)
    assert acp.get(timeout=1)[1] == ("cancelled" if scenario == "cancel" else "error")
    assert hand.sent.empty() and hand._motion_owner is None


def test_cancel_during_gripper(rig):
    call, arm, hand, acp, _ = rig
    call("handover_give", **TRANSFER)
    cmd = arm.sent.get(timeout=1)
    arm.update(-5)
    arm.finish(cmd, force=feedback())
    move = hand.sent.get(timeout=1)
    call("stopmotion")
    assert hand.sent.get(timeout=1) == ["STOP", move[1]]
    hand.finish(move, "cancelled")
    assert acp.get(timeout=1)[1] == "cancelled"
    assert arm.sent.empty() and hand.sent.empty()


def test_mcp_to_acp_loopback(rig, monkeypatch):
    _, arm, _, _, plugin = rig
    completed = queue.Queue()

    class Core(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            completed.put((self.path, body))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps({"ok": True, "action_id": body["action_id"]}).encode())

    bundle = DriverBundle([plugin])
    plugin.callback = plugin._post_completion
    with ThreadingHTTPServer(("127.0.0.1", 0), Core) as core, ThreadingHTTPServer(
            ("127.0.0.1", 0), make_handler(lambda: bundle, "franka-fr3", "franka-fr3-driver")) as mcp:
        monkeypatch.setenv("AGENT_CORE_URL", f"http://127.0.0.1:{core.server_port}")
        for server in (core, mcp):
            threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            args = dict(PRESS, action="wipe", wipe_axis="+x", stroke_mm=12)
            message = dict(jsonrpc="2.0", id=1, method="tools/call",
                           params=dict(name="force_interact", arguments=args))
            request = urllib.request.Request(f"http://127.0.0.1:{mcp.server_port}/mcp",
                                             data=json.dumps(message).encode(),
                                             headers={"Content-Type": "application/json"})
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with opener.open(request, timeout=3) as response:
                reply = json.loads(json.load(response)["result"]["content"][0]["text"])
            cmd = arm.sent.get(timeout=1)
            assert cmd[2] == "1"
            arm.finish(cmd, force=dict(feedback("retreat"), work_s=3, work_mae_n=.4))
            path, body = completed.get(timeout=2)
            assert path == "/api/acp/complete"
            assert body["tool"] == "force_interact" and body["action_id"] == reply["action_id"]
            assert body["status"] == "completed" and body["result"]["force"]["work_mae_n"] == .4
        finally:
            mcp.shutdown()
            core.shutdown()


def test_early_failure_waits_for_http_response(rig):
    _, _, hand, acp, plugin = rig
    hand.update(False, .06)
    admission = plugin.dispatch("handover_give", TRANSFER)["action_id"]
    # Force the worker to reach its terminal result before the response hook.
    deadline = time.monotonic() + 1
    while not plugin.active.result and time.monotonic() < deadline:
        time.sleep(.005)
    assert plugin.active.result["status"] == "error" and acp.empty()
    plugin.response_sent(admission)
    assert acp.get(timeout=1)[:2] == (admission, "error")


def test_no_hand_command_after_missing_grasp(rig):
    call, arm, hand, acp, _ = rig
    hand.update(False, .06)
    call("handover_give", **TRANSFER)
    assert acp.get(timeout=1)[1] == "error"
    assert arm.sent.empty() and hand.sent.empty()


def test_feedback_fault_during_hand_stops_existing_command(rig):
    call, arm, hand, acp, _ = rig
    call("handover_give", **TRANSFER)
    cmd = arm.sent.get(timeout=1)
    arm.update(-5)
    arm.finish(cmd, force=feedback())
    move = hand.sent.get(timeout=1)
    arm.update(-30)
    assert hand.sent.get(timeout=1) == ["STOP", move[1]]
    hand.finish(move, "cancelled")
    assert acp.get(timeout=1)[1] == "error"


def test_backend_readiness_and_sample_validation(rig):
    call, arm, hand, acp, _ = rig
    for data in ({"rt_kernel": False}, {"capabilities": []}, {"robot_mode": 2}):
        arm.update(**data)
        call("press", **PRESS)
        assert acp.get(timeout=1)[1] == "error" and arm.sent.empty()
    # Read-only handover is allowed on a standard kernel when FIFO is available.
    arm.update(rt_kernel=False, sched_fifo=True)
    call("handover_give", **TRANSFER)
    cmd = arm.sent.get(timeout=1)
    assert cmd[0] == "FORCE" and cmd[2] == "2"
    arm.finish(cmd, "cancelled")
    assert acp.get(timeout=1)[1] == "cancelled"
    # Handover still requires FIFO scheduling.
    arm.update(rt_kernel=False, sched_fifo=False)
    call("handover_give", **TRANSFER)
    assert acp.get(timeout=1)[1] == "error" and arm.sent.empty()
    with pytest.raises(ValueError):
        arm.update(float("nan"))
    with pytest.raises(ValueError):
        arm.update(force={"phase": "triggered"})


def test_build_plugins_registers_force_interact():
    import device
    plugins = device.build_plugins({}, "franka", None, access_configured=lambda: False)
    try:
        names = [t["name"] for p in plugins for t in p.get_tools()]
        assert "force_interact" in names
        sensor = next(p for p in plugins if type(p).__name__ == "FrankaPlugin")
        gripper = next(p for p in plugins if type(p).__name__ == "GripperPlugin")
        force = next(p for p in plugins if type(p).__name__ == "ForceInteractPlugin")
        assert force.arms is sensor._manager
        assert force.hands is gripper._manager
        assert force.enabled is False and force.receive is False
    finally:
        for p in reversed(plugins):
            if type(p).__name__ != "PnpRemoteTeleopPlugin":
                p.stop()


def test_handover_wait_does_not_block_gripper_emergency_stop(rig):
    call, arm, hand, acp, _ = rig
    hand.register_owner("gripper_card")
    call("handover_give", **TRANSFER)
    cmd = arm.sent.get(timeout=1)
    assert hand.is_reserved() and hand._active is None
    result = hand.stop_gripper("gripper_card")
    assert result["status"] in ("stopping", "idle", "succeeded")
    stop_cmd = hand.sent.get(timeout=1)
    assert stop_cmd[0] == "STOP"
    hand._accept(json.dumps({"event": "stop", "command_id": stop_cmd[1], "status": "stopped"}))
    call("stopmotion")
    arm.finish(cmd, "cancelled")
    assert acp.get(timeout=1)[1] == "cancelled"


def test_controller_configuration_not_ready_returns_standard_error(rig):
    call, arm, _, _, plugin = rig
    plugin.configuration = Mock()
    plugin.configuration.snapshot.side_effect = RuntimeError("Discovering controller")
    reply = call("press", **dict(PRESS, arm="left"))
    assert reply["state"] == "error"
    assert reply["code"] == "CONTROLLER_CONFIGURATION_NOT_READY"
    assert arm.sent.empty()


def test_arm_ip_update_rejected_when_session_reserved(rig):
    _, arm, _, _, _ = rig
    from device import JointControlPlugin
    arm.register_owner("force_job")
    arm.reserve_motion("force_job")
    plugin = JointControlPlugin({"motion_arm_ips": {"left": ADDRESS, "right": "192.0.2.2"}},
                                "franka", None, manager=Mock(_lock=threading.Lock(),
                                _sessions={ADDRESS: (arm, None)}))
    with pytest.raises(RuntimeError, match="active"):
        plugin._apply_arm_ip_mapping({"left": "192.0.2.3", "right": "192.0.2.4"})


def test_env_flag_overrides_and_invalid_value(monkeypatch):
    monkeypatch.setenv("FRANKA_FORCE_INTERACT_ENABLED", "true")
    monkeypatch.setenv("FRANKA_FORCE_INTERACT_ALLOW_RECEIVE", "1")
    enabled = ForceInteractPlugin({}, None, None)
    assert enabled.enabled is True and enabled.receive is True
    monkeypatch.setenv("FRANKA_FORCE_INTERACT_ENABLED", "false")
    monkeypatch.setenv("FRANKA_FORCE_INTERACT_ALLOW_RECEIVE", "0")
    disabled = ForceInteractPlugin({"force_interact": {"enabled": True, "allow_receive": True}}, None, None)
    assert disabled.enabled is False and disabled.receive is False
    monkeypatch.setenv("FRANKA_FORCE_INTERACT_ENABLED", "maybe")
    with pytest.raises(ValueError, match="FRANKA_FORCE_INTERACT_ENABLED"):
        ForceInteractPlugin({}, None, None)


def test_plugin_stop_swallows_broken_pipe_error(rig):
    call, arm, _, acp, plugin = rig
    call("press", **PRESS)
    cmd = arm.sent.get(timeout=1)
    orig = arm.stop_motion
    arm.stop_motion = Mock(side_effect=RuntimeError("Broken pipe"))
    try:
        plugin.stop()
    finally:
        arm.stop_motion = orig
    arm.finish(cmd, "failed", error="pipe closed")
    assert acp.get(timeout=1)[1] == "error"


def test_cancel_during_submit_still_sends_stop(rig):
    call, arm, _, acp, plugin = rig
    entered = threading.Event()
    proceed = threading.Event()
    orig_force = arm.force_interact

    def delayed_submit(owner, fields):
        entered.set()
        proceed.wait(timeout=2)
        return orig_force(owner, fields)

    arm.force_interact = delayed_submit
    try:
        call("press", **PRESS)
        assert entered.wait(timeout=1)
        assert call("stopmotion")["state"] == "stopping"
        proceed.set()
        cmd = arm.sent.get(timeout=1)
        assert cmd[0] == "FORCE"
        stop_cmd = arm.sent.get(timeout=1)
        assert stop_cmd == ["STOP", cmd[1]]
        arm.finish(cmd, "cancelled")
        assert acp.get(timeout=1)[1] == "cancelled"
    finally:
        arm.force_interact = orig_force


def test_cancel_during_submit_preserves_backend_failure(rig):
    call, arm, _, acp, _ = rig
    entered = threading.Event()
    proceed = threading.Event()
    orig_force = arm.force_interact

    def delayed_submit(owner, fields):
        entered.set()
        proceed.wait(timeout=2)
        return orig_force(owner, fields)

    arm.force_interact = delayed_submit
    try:
        call("press", **PRESS)
        assert entered.wait(timeout=1)
        assert call("stopmotion")["state"] == "stopping"
        proceed.set()
        cmd = arm.sent.get(timeout=1)
        assert arm.sent.get(timeout=1) == ["STOP", cmd[1]]
        arm.finish(cmd, "failed", error="Backend stop failed")
        _, status, result = acp.get(timeout=1)
        assert status == "error"
        assert "Backend stop failed" in result["error"]
    finally:
        arm.force_interact = orig_force
