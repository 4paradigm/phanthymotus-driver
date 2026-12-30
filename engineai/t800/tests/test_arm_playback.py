"""Standalone drawing on the real T800 control loop with synthetic measurements."""
import io
import json
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from queue import Queue
from types import SimpleNamespace

import pytest

from test_arm_servo import Rig
from test_contracts import load_main_without_ros


HOME = [0., .35, 0., -.7, 0., 0., -.35, 0., -.7, 0.]
DRAW = dict(left="circle", right="square", size_cm=4, speed_scale=1.25, laps=1)


@pytest.fixture
def rig():
    r = Rig(dry=True)
    r.events = Queue()
    r.plugin._motion.notify = lambda *args: r.events.put(args)
    r.observe(HOME)
    yield r
    r.plugin.stop()


def tick(r, angles=None, dt=.01):
    p = r.plugin
    r.now += dt
    r.observe(angles if angles is not None else (p._position if p._owned else HOME))
    r.state._set("motion_state", {"current_motion_task": "lower_body_balance"})
    r.state._set("battery", {"enabled": True, "error_code": 0})
    r.state._set("motor_health", r.motor)
    with p.admission_lock:
        p._control_step()


def takeover(r):
    p = r.plugin
    assert p.dispatch("config", {"enable_motion": True})["enable_motion"]
    assert p.dispatch("start", {})["dry_run"]
    assert "error" in p.dispatch("confirm_takeover", {"_trace_id": "agent"})
    assert "error" in p.dispatch("draw", DRAW)
    assert "error" in p.dispatch("confirm_takeover", {"enable_motion": True})
    assert p._robot is None
    assert not p.dispatch("confirm_takeover", {})["dry_run"]
    assert p.motion_active()
    for _ in range(51):
        tick(r)
    assert r.out[-1].weight == 1 and r.out[-1].position == HOME
    return p


def test_local_mode_is_dry_even_with_live_external_profile():
    r = Rig(dry=False)
    p = r.plugin
    for args in ({"confirm": True, "enable_motion": True},
                 {"input_topics": {"skeleton": "/test/state/joints"}}):
        started = p.dispatch("start", args)
        assert started["standalone"] and started["dry_run"] and not started["enable_motion"]
        assert "error" in p.dispatch("config", {"enable_motion": True})
        assert "error" in p.dispatch("confirm_takeover", {})
        assert p._sub is None and p._robot is None
        p.stop()
    assert "error" in p.dispatch("start", {"input_topic": "/vla", "input_topics": ["/test/state/joints"]})
    assert not r.start()["standalone"]
    assert "error" in p.dispatch("draw", DRAW)
    assert "error" in p.dispatch("confirm_takeover", {})
    p.stop()


def test_preview_and_dry_run_do_not_publish_or_forge_feedback(rig):
    p = rig.plugin
    p.dispatch("start", {})
    pose = p.dispatch("get_pose", {})
    assert pose["frame"] == "LINK_WAIST_YAW" and set(pose["position_m"]) == {"arm_l", "arm_r"}
    args = dict(DRAW, left="custom", left_outline=[[0, .5], [.5, 1], [1, .5], [.5, 0]], _trace_id="draw")
    preview = p.dispatch("draw", dict(args, preview=True))
    assert preview["status"] == "preview" and preview["clearance_m"] >= .01
    assert "action_id" not in preview and not p._motion.job and p._position is None
    tick(rig)
    result = p.dispatch("draw", args)
    assert result["status"] == "accepted" and result["dry_run"]
    assert "error" in p.dispatch("draw", DRAW)
    p.response_sent("wrong-id")
    tick(rig)
    assert p._motion.job.sent == 0
    p.response_sent(result["action_id"])
    for _ in range(result["frames"]):
        tick(rig)
    ident, status, done, tool = rig.events.get(timeout=1)
    assert ident == result["action_id"] and status == "completed" and tool == "arm_servo"
    assert done["dry_run"] and done["sent_frames"] == preview["frames"]
    assert p._robot is None and not p.motion_active()
    assert p.dispatch("get_pose", {})["position_m"] == pose["position_m"]
    assert p.dispatch("interrupt", {})["state"] == "running"
    assert p.dispatch("info", {})["preview"] != HOME


def test_virtual_robot_tracks_every_frame_then_confirms_endpoint(rig):
    p = takeover(rig)
    job = p.dispatch("draw", dict(DRAW, size_cm=8, speed_scale=4))
    assert job["status"] == "accepted" and not job["dry_run"]
    assert job["planned_speed_scale"] == 4 and not job["speed_limited"]
    assert max(p._descriptor.max_velocity) == .5
    assert p.dispatch("info", {})["ik_limits"]["max_speed_rad_s"] == 1.6
    p.response_sent(job["action_id"])
    plan = p._motion.job.plan
    assert job["duration_s"] == pytest.approx(job["approach_duration_s"] + job["path_duration_s"])
    previous, peak = HOME, 0.
    for i, frame in enumerate(plan.samples):
        tick(rig)
        msg = rig.out[-1]
        assert msg.position == frame.tolist()
        assert msg.velocity == plan.velocities[i].tolist()
        assert msg.joint_indices == list(range(13, 23))
        assert max(abs(a-b) for a, b in zip(msg.position, previous)) <= .016
        previous = msg.position
        if i >= plan.approach:
            peak = max(peak, *map(abs, msg.velocity))
    assert .5 < peak <= 1.6 and msg.velocity == [0.] * 10
    assert rig.events.empty() and p._motion.job is not None
    tick(rig)
    _, status, result, _ = rig.events.get(timeout=1)
    assert status == "completed" and result["final_error_rad"] == 0.
    assert result["playback_speed_scale"] == 4
    assert result["playback_path_s"] == job["path_duration_s"]
    assert p.dispatch("get_pose", {})["last_result"] == result
    assert p.motion_active() and rig.out[-1].velocity == [0.] * 10
    p.halt()
    assert rig.out[-1].weight == 0 and not p.motion_active()
    assert p.dispatch("resume", {"confirm": True})["dry_run"]
    assert "error" in p.dispatch("draw", DRAW)
    assert p.stop()["state"] == "stopped"


@pytest.mark.parametrize("refresh,reason", [(False, "joint feedback stale"), (True, "arm playback stalled")])
def test_fast_motion_stops_on_stale_feedback_or_missed_writes(rig, refresh, reason):
    p = takeover(rig)
    job = p.dispatch("draw", dict(DRAW, size_cm=8, speed_scale=4))
    p.response_sent(job["action_id"])
    tick(rig)
    if refresh:
        # Current feedback, but more than two playback periods since the last write.
        tick(rig, dt=.025)
    else:
        # Below both the 100 ms stall timeout and the 200 ms feedback timeout.
        assert .09 * job["peak_joint_speed_rad_s"] > p._lead
        rig.now += .09
        p._control_step()
    _, status, result, _ = rig.events.get(timeout=1)
    assert status == "error" and result["reason"] == reason
    assert rig.out[-1].weight == 0 and p._phase == "paused"


@pytest.mark.parametrize("failure", ["tracking", "stale", "stall", "preempt", "arrival"])
def test_stop_on_fault_or_preemption(rig, failure):
    p = takeover(rig)
    job = p.dispatch("follow_path", {"points_cm": [[0]*6, [0, 0, 1, 0, 0, 0]], "speed_scale": 2})
    p.response_sent(job["action_id"])
    tick(rig)
    if failure == "tracking":
        tick(rig, [.2, *HOME[1:]])
    elif failure == "stale":
        rig.state._updated["joints"] -= 1.
        p._control_step()
    elif failure == "stall":
        tick(rig, dt=.11)
    elif failure == "preempt":
        assert p.pause_for_explicit_command("teleop_control.start")
    else:
        for _ in range(job["frames"] - 1):
            tick(rig)
        for _ in range(76):
            tick(rig, [p._position[0] + .04, *p._position[1:]])
    ident, status, result, _ = rig.events.get(timeout=1)
    assert status == ("cancelled" if failure == "preempt" else "error")
    assert ident == job["action_id"] and result["reason"]
    assert rig.out[-1].weight == 0 and p._phase == "paused" and not p.motion_active()
    n = len(rig.out)
    tick(rig)
    assert len(rig.out) == n and rig.events.empty()


def test_planning_can_be_interrupted_before_acceptance(rig, monkeypatch):
    p = rig.plugin
    p.dispatch("start", {})
    entered = threading.Event()

    def block(q, body, spec, cancel, **kwargs):
        entered.set()
        assert cancel.wait(2)
        raise ValueError("planning cancelled")

    monkeypatch.setattr(p._motion.planner, "plan", block)
    results = []
    thread = threading.Thread(target=lambda: results.append(p.dispatch("draw", DRAW)))
    thread.start()
    assert entered.wait(1)
    assert p.dispatch("interrupt", {})["state"] == "paused"
    thread.join(1)
    assert len(results) == 1 and results[0]["error"] == "planning cancelled"
    assert not p._motion.job and rig.events.empty()


def test_mcp_reply_arms_playback(rig):
    p = rig.plugin
    p.dispatch("start", {})
    main = load_main_without_ros()
    main._bundle = SimpleNamespace(_streaming_servos={"arm_servo": p},
                                   dispatch=lambda name, args: p.dispatch(args.pop("action"), args))
    with ThreadingHTTPServer(("127.0.0.1", 0), main.make_handler()) as server:
        thread = threading.Thread(target=server.handle_request)
        thread.start()
        rpc = dict(jsonrpc="2.0", id=1, method="tools/call",
                   params=dict(name="arm_servo", arguments=dict(action="draw", **DRAW)))
        url = f"http://127.0.0.1:{server.server_port}/mcp"
        with urllib.request.urlopen(url, json.dumps(rpc).encode(), timeout=5) as response:
            answer = json.loads(json.load(response)["result"]["content"][0]["text"])
        thread.join(1)
        assert answer["status"] == "accepted"
        assert p._motion.job.replied.wait(1)
    tick(rig)
    assert p._motion.job.sent == 1


def test_interrupt_cancels_takeover_before_first_write(rig):
    p = rig.plugin
    p.dispatch("config", {"enable_motion": True})
    p.dispatch("start", {})
    assert not p.dispatch("confirm_takeover", {})["dry_run"]
    assert p.dispatch("interrupt", {})["state"] == "paused"
    tick(rig)
    assert not rig.out and not p.motion_active()


def test_early_tick_does_not_drop_or_clip_sample(rig):
    p = rig.plugin
    p.dispatch("start", {})
    accepted = p.dispatch("draw", DRAW)
    p.response_sent(accepted["action_id"])
    job = p._motion.job
    tick(rig)
    tick(rig, dt=.003)  # Even a tiny displacement may not compress the velocity ramp.
    assert job.sent == 1
    for _ in range(49):
        tick(rig)
    tick(rig, dt=.0001)
    assert job.sent == 50 and p._phase == "running"
    tick(rig)
    assert job.sent == 51 and p._position == job.plan.samples[50].tolist()


def test_small_scheduler_jitter_keeps_the_frame_and_rechecks_feedback(rig, monkeypatch):
    p = takeover(rig)
    result = p.dispatch("draw", dict(DRAW, speed_scale=4))
    p.response_sent(result["action_id"])
    tick(rig)
    job = p._motion.job
    first = job.last_write

    def wake(delay):
        assert 0 < delay <= .002
        rig.now += delay + .0001

    monkeypatch.setattr("arm_playback.time", SimpleNamespace(sleep=wake))
    tick(rig, dt=.008)
    assert job.sent == 2 and .0095 <= job.last_write - first < .01
    monkeypatch.setattr("arm_playback.time", SimpleNamespace(sleep=lambda _: setattr(rig, "now", rig.now + .09)))
    tick(rig, dt=.008)
    assert job.sent == 2 and rig.out[-1].weight == 0 and p._reason == "joint feedback stale"


def test_slow_check_aborts_before_writing(rig, monkeypatch):
    p = takeover(rig)
    accepted = p.dispatch("draw", DRAW)
    p.response_sent(accepted["action_id"])
    monkeypatch.setattr(p._motion, "_check_live", lambda _: setattr(rig, "now", rig.now + .11))
    n = len(rig.out)
    tick(rig)
    assert len(rig.out) == n + 1 and rig.out[-1].weight == 0
    assert "too long" in p._reason


def test_acp_retries_only_terminal_event_until_matching_ack(rig, monkeypatch):
    responses = iter(("unknown", "arms-id"))
    monkeypatch.setattr(rig.device, "_t800_acp_transport", lambda: ("http://localhost/api/acp/complete", None, None))
    monkeypatch.setattr(rig.device.time, "sleep", lambda _: None)
    calls = []

    def post(req, **kwargs):
        calls.append(json.loads(req.data))
        return io.BytesIO(json.dumps(dict(ok=True, action_id=next(responses))).encode())

    monkeypatch.setattr(urllib.request, "urlopen", post)
    assert rig.device._t800_acp_notify("arms-id", "completed", {}, "arm_servo")
    assert len(calls) == 2 and calls[0] == calls[1]


def test_browser_cannot_invoke_manual_takeover(rig):
    main = load_main_without_ros()
    with ThreadingHTTPServer(("127.0.0.1", 0), main.make_handler()) as server:
        thread = threading.Thread(target=server.handle_request)
        thread.start()
        rpc = dict(jsonrpc="2.0", id=1, method="tools/call",
                   params=dict(name="arm_servo", arguments=dict(action="confirm_takeover")))
        req = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/mcp",
                                     data=json.dumps(rpc).encode(), headers={"Origin": "https://example.com"})
        with urllib.request.urlopen(req, timeout=5) as response:
            assert json.load(response)["error"]["code"] == -32600
        thread.join(1)
