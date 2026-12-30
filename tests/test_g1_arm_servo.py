"""G1 arm_servo contract tests. Optional integration uses the ActuCore #544 checkout."""
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

G1 = Path(__file__).resolve().parents[1] / "unitree" / "g1"
sys.path.insert(0, str(G1))
try:
    import arm_servo as servo
    from g1_joints import skeleton
finally:
    sys.path.remove(str(G1))


def setup_card(model="g1_23", dry_run=True):
    motors = [NS(mode=0, q=0.) for _ in range(35)]
    source = Mock()
    source.snapshot.side_effect = lambda: NS(sampled_ns=time.monotonic_ns(), message=NS(motor_state=motors))
    card = servo.G1ArmServo(dict(model=model, dry_run=dry_run), "g1", Mock(), source,
                            lambda: dict(fsm_id=500, ts=time.time()))
    for i in card.ids:
        motors[i].mode = 1
    card.node = Mock()
    card._subscribe = Mock()
    return card, motors


def start(card):
    return card.dispatch("start", {"input_topics": ["/ik"]})


def start_and_confirm(card, topic="/ik"):
    assert card.dispatch("config", {"enable_motion": True})["dry_run"]
    args = {"input_topic": topic} if topic else {}
    result = card.dispatch("start", args)
    assert result["dry_run"] and result["enable_motion"] and not result["owns_arms"]
    return card.dispatch("confirm_takeover", {})


def command(card, **changes):
    now = max(int(time.time()*1000), (card.live_floor or 0) + 1)
    msg = dict(schema="motus.control/1", mode="joint_position", seq=1, source="actucore:ik",
               priority=50, dof=len(card.ids), values=[0.] * len(card.ids),
               stamp_ms=now, obs_stamp_ms=now, ttl_ms=66)
    msg.update(changes)
    return json.dumps(msg)


@pytest.mark.parametrize("model,n", [("g1_23", 5), ("g1_29", 7)])
def test_descriptor(model, n):
    card, motors = setup_card(model)
    assert card.ids == tuple(range(15, 15+n)) + tuple(range(22, 22+n))
    assert card.desc.joint_names[n] == "right_shoulder_pitch_joint"
    assert card.desc.lower[1] != card.desc.lower[n+1]
    assert card.raw["urdf_topic"] == "/g1/arm_servo/urdf"
    assert card.get_tool()["topic_in"][0]["format"] == "control/joint"
    motors[20].mode ^= 1
    assert start(card)["state"] == "error"


def test_dry_run_lifecycle_and_feedback():
    card, motors = setup_card()
    with patch.object(servo, "ArmSdkChannel") as sdk:
        assert start(card)["state"] == "running"
        old = card.generation
        card.receive(command(card), old)
        assert card.frames == 1
        assert card.dispatch("pause", {})["state"] == "paused"
        assert card.dispatch("resume", {})["state"] == "running"
        card.receive(command(card), old)
        assert card.frames == 1
        motors[15].q = float("nan")
        card.tick()
        assert card.paused
        card.low_state.snapshot.side_effect = lambda: NS(sampled_ns=time.monotonic_ns()-300_000_000)
        assert card.dispatch("resume", {})["state"] == "error"
        card.stop()
        sdk.assert_not_called()


@pytest.mark.parametrize("changes", [dict(obs_stamp_ms=0), dict(ttl_ms=300), dict(dof=14),
                                     dict(values=[10.] * 10), dict(values=[float("nan")] * 10)])
def test_reject_invalid_frame(changes):
    card, _ = setup_card()
    start(card)
    card.receive(command(card, **changes), card.generation)
    assert card.frames == 0 and card.error


@pytest.mark.parametrize("model", ["g1_23", "g1_29"])
@pytest.mark.parametrize("side", ["lower", "upper"])
def test_raw_arm_limits_after_arbitration_before_write(model, side):
    card, _ = setup_card(model)
    assert start(card)["state"] == "running"
    baseline = card.last
    target = list(baseline)
    target[-1] = card.desc.lower[-1] - .01 if side == "lower" else card.desc.upper[-1] + .01

    def send(**kwargs):
        card.receive(command(card, **kwargs), card.generation)

    send(values=target, obs_stamp_ms=0)
    send(values=target)
    assert card.desc.joint_names[-1] in card.error
    send(values=target, source="low", priority=1)
    send()  # The rejected winning frame consumed seq 1.
    assert card.sink.counters == {"dropped": 3, "rejected": 1}
    assert card.frames == 0 and card.last == baseline and not card.paused
    send(seq=2)
    assert card.frames == 1 and card.last == baseline


def test_clamped_illegal_destination_never_reaches_sdk(monkeypatch):
    card, _ = setup_card()
    sdk = Mock(weight=0.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card)["owns_arms"]
    sdk.publish_servo_position.reset_mock()
    target = list(card.last)
    target[0], target[-1] = .03, card.desc.upper[-1] + .01
    card.receive(command(card, values=target), card.generation)
    sdk.publish_servo_position.assert_not_called()
    assert not card.sink.stats()["active"] and not card.paused
    target[-1] = 0.
    card.receive(command(card, values=target, seq=2), card.generation)
    sdk.publish_servo_position.assert_called_once()
    assert sdk.publish_servo_position.call_args.args[0][0] == pytest.approx(servo.STEP)
    assert card.sink.counters == {"rejected": 1, "clamped": 1}


def test_live_writer_and_watchdog(monkeypatch):
    card, motors = setup_card(dry_run=False)
    motors[15].q = .2
    sdk = Mock(weight=0.)
    sdk.publish_servo_position.return_value = True
    factory = Mock(return_value=sdk)
    monkeypatch.setattr(servo, "ArmSdkChannel", factory)
    # The ramp runs on a synthetic clock. Only the sink clock should
    # advance when this test triggers its watchdog.
    clock = Mock(wraps=time)
    clock.sleep = lambda _: None
    clock.monotonic.return_value = 0.
    monkeypatch.setattr(servo, "time", clock)
    assert start_and_confirm(card)["owns_arms"]
    assert card.occupies_arms()
    assert factory.call_args.kwargs["grippers"] is False
    assert sdk.publish_servo_position.call_args.args[0][0] == .2
    sdk.weight = 1.
    card.receive(command(card, values=[.205] + [0.]*9), card.generation)
    assert card.frames == 1
    writes = sdk.publish_servo_position.call_count
    card.sink._clock = lambda: card.sink._last_apply_ms + 300
    card.tick()
    assert card.sink.stats()["holding"] and sdk.publish_servo_position.call_count == writes
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.occupies_arms()
    sdk.publish_servo_position.return_value = False
    assert card.dispatch("stop", {})["state"] == "error"
    assert card.occupies_arms()
    assert start(card)["state"] == "error"
    sdk.publish_servo_position.return_value = True
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card.occupies_arms()
    assert sdk.publish_servo_position.call_args.kwargs["weight"] == 0.
    sdk.close.assert_called_once()


@pytest.mark.parametrize("ttl,obs_age,delay,accepted", [
    (24, 0, 60, False),        # command expired while checking LowState
    (100, 230, 20, False),     # observation exactly at its deadline
    (100, 230, 19, True),      # both still valid
])
def test_external_lease_rechecked_after_feedback(monkeypatch, ttl, obs_age, delay, accepted):
    card, _ = setup_card()
    sdk = Mock(weight=0.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    clock = Mock(wraps=time)
    clock.sleep = lambda _: None
    clock.monotonic.return_value = 10.
    monkeypatch.setattr(servo, "time", clock)
    assert start_and_confirm(card)["owns_arms"]
    sdk.weight = 1.
    sdk.publish_servo_position.reset_mock()
    now = card.live_floor + 500
    clock.time_ns.return_value = now * 1_000_000
    card.sink._wall_clock = lambda: now
    read = card._feedback

    def wait_for_feedback():
        clock.monotonic.return_value = 10. + delay / 1000
        clock.time_ns.return_value = (now + delay) * 1_000_000
        return read()

    card._feedback = wait_for_feedback
    card.receive(command(card, stamp_ms=now, ttl_ms=ttl, obs_stamp_ms=now-obs_age,
                         values=[.005]+[0.]*9), card.generation)
    assert sdk.publish_servo_position.call_count == int(accepted)
    assert card.frames == int(accepted) and card.paused is not accepted
    assert card.last[0] == (.005 if accepted else 0.)
    if not accepted:
        assert "deadline" in card.error and card.sink.counters["rejected"] == 1
    assert card.dispatch("stop", {})["state"] == "idle"


def test_expired_takeover_sample_cannot_increase_weight(monkeypatch):
    card, _ = setup_card()
    sdk = Mock(weight=0.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    clock = Mock(wraps=time)
    clock.sleep = lambda _: None
    clock.monotonic.side_effect = [0., servo.CHECK_TTL_S]
    monkeypatch.setattr(servo, "time", clock)
    result = start_and_confirm(card)
    assert result["state"] == "error" and "deadline missed" in result["message"]
    assert card.dry and not card.occupies_arms()
    assert all(c.kwargs["weight"] == 0. for c in sdk.publish_servo_position.call_args_list)
    sdk.close.assert_called_once()


@pytest.mark.parametrize("conflict", ["arm", "servo", "servo_eef", "teleop_control"])
def test_peer_registration_is_allowed(conflict):
    plugins = dict(state=dict(enabled=True), loco=dict(enabled=True), arm_servo=dict(enabled=True))
    cfg = dict(plugins=plugins)
    servo.validate_config(cfg)
    (cfg if conflict == "teleop_control" else plugins)[conflict] = dict(enabled=True)
    servo.validate_config(cfg)


def test_legacy_live_config_without_loco_allows_only_dry_run():
    servo.validate_config(dict(plugins=dict(state=dict(enabled=True), arm_servo=dict(dry_run=False))))
    card, _ = setup_card(dry_run=False)
    card.get_fsm = None
    with patch.object(servo, "ArmSdkChannel") as sdk:
        result = start_and_confirm(card)
        assert result["state"] == "error" and "FSM" in result["message"]
        assert card.active and card.dry and not card.occupies_arms()
        sdk.assert_not_called()


@pytest.mark.parametrize("model", ["g1_23", "g1_29"])
def test_actucore_ik(model):
    ik_module = pytest.importorskip(
        "actucore.plugins.ik.plugin", reason="add ActuCore PR #544 checkout to PYTHONPATH")
    card, motors = setup_card(model)
    n = len(card.ids)//2
    motors[16].q, motors[23].q = .35, -.35
    ik = ik_module.IKPlugin({}, None)
    ik._open_ros = Mock()
    ik._fire_acp_async = Mock()
    ik._fetch_urdf_from_topic = Mock(return_value=card.xml)
    result = ik.dispatch("ik", dict(action="start", control_interface=card.raw, input_topic="/g1/state/joints"))
    assert result["state"] == "running", result
    ik._fetch_urdf_from_topic.assert_called_once_with(card.raw["urdf_topic"])
    assert set(result["arms"]) == {"arm_l", "arm_r"}
    assert start(card)["state"] == "running"

    def observe():
        joints = [dict(idx=i, q=m.q) for i, m in enumerate(motors)]
        state = skeleton(joints, [1, 0, 0, 0], int(time.time()*1000))
        ik._on_json_input(NS(data=json.dumps(state)))

    for action in [dict(action="move_by", arm="arm_l", dz=.005),
                   dict(action="move_by", arm="arm_r", dx=.005),
                   dict(action="move_joints", arms={a: dict(deltas=[.015]+[0.]*(n-1))
                                                    for a in ("arm_l", "arm_r")})]:
        observe()
        result = ik.dispatch("ik", action)
        assert result["ok"], result
        before = card.frames
        for _ in range(150):
            observe()
            msg = ik.next_command()
            if msg is None:
                break
            if "arm" in action:
                held = card.ids[n:] if action["arm"] == "arm_l" else card.ids[:n]
                assert all(msg["values"][card.ids.index(i)] == motors[i].q for i in held)
            previous = card.frames
            card.receive(json.dumps(msg), card.generation)
            assert card.frames == previous + 1
            assert not card.error and card.last == tuple(msg["values"])
            for i, value in zip(card.ids, card.last):
                motors[i].q = value
            time.sleep(1/servo.HZ)
        else:
            pytest.fail("IK queue did not drain")
        assert card.frames > before
    # Planning between moves can exceed the watchdog on a slow host.
    # Its idle holds count as drops, independently of the submitted frames.
    assert card.sink.stats()["counters"]["applied"] == card.frames


def test_takeover_interrupt_returns_weight(monkeypatch):
    card, _ = setup_card(dry_run=False)
    sdk = Mock(weight=0.)

    def write(q, weight):
        sdk.weight = weight
        card.interrupt.set()
        return True

    sdk.publish_servo_position.side_effect = write
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    result = start_and_confirm(card)
    assert result["state"] == "error" and "interrupted" in result["message"]
    assert sdk.weight == 0.
    sdk.close.assert_called_once()
    assert card._subscribe.call_count == 1  # only the dry subscription
    assert card.paused and card.dry and not card.occupies_arms()


def test_model_publisher_and_cleanup(monkeypatch):
    card, _ = setup_card()
    node = Mock()
    monkeypatch.setitem(sys.modules, "rclpy.node", NS(Node=Mock(return_value=node)))
    monkeypatch.setitem(sys.modules, "rclpy.qos", NS(
        DurabilityPolicy=NS(TRANSIENT_LOCAL="latched"), QoSProfile=NS,
        ReliabilityPolicy=NS(RELIABLE="reliable")))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", NS(String=NS))
    card.node = None
    card.start()
    _, topic, qos = node.create_publisher.call_args.args
    assert topic == card.raw["urdf_topic"]
    assert (qos.depth, qos.durability, qos.reliability) == (1, "latched", "reliable")
    assert node.create_publisher.return_value.publish.call_args.args[0].data == card.xml
    card.stop()
    node.destroy_node.assert_called_once()


def test_waist_and_arm_servo_exclude_each_other():
    from unitree.g1.waist import WaistPlugin

    card, _ = setup_card(dry_run=False)
    waist = WaistPlugin(None, None, lambda: {"available": True}, None, servos=[card])
    for action in ("start", "resume", "confirm_takeover"):
        assert waist.conflicts(card.get_tool(), action, {})
    for action in ("pause", "stop", "info"):
        assert not waist.conflicts(card.get_tool(), action, {})
    waist.check_owners()
    card.channel = Mock()
    with pytest.raises(ValueError, match="arm_servo"):
        waist.check_owners()


@pytest.mark.parametrize("model", ["g1_23", "g1_29"])
def test_start_and_resume_slew_from_hold(model):
    card, motors = setup_card(model)
    motors[15].q = .2
    assert start(card)["state"] == "running"
    target = [.235] + [0.] * (len(card.ids) - 1)
    card.receive(command(card, values=target), card.generation)
    assert card.last[0] == pytest.approx(.21)
    assert card.frames == 1 and not card.paused
    assert card.sink.stats()["counters"] == {"clamped": 1}
    assert card.dispatch("pause", {})["state"] == "paused"
    assert card.dispatch("resume", {})["state"] == "running"
    card.receive(command(card, values=target), card.generation)
    assert card.last[0] == pytest.approx(.22)
    assert card.frames == 2 and not card.paused
    card.sink._clock = lambda: card.sink._last_apply_ms + 34
    for seq in (2, 3):
        card.receive(command(card, seq=seq, values=target), card.generation)
    assert card.last == tuple(target)
    assert card.frames == 4 and not card.paused


def test_live_first_step_still_checks_tracking(monkeypatch):
    card, motors = setup_card(dry_run=False)
    sdk = Mock(weight=0.)
    sdk.publish_servo_position.return_value = True
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card)["owns_arms"]
    sdk.weight = 1.
    card.receive(command(card, values=[.03] + [0.]*9), card.generation)
    assert sdk.publish_servo_position.call_args.args[0][0] == pytest.approx(.01)
    assert card.dispatch("pause", {})["state"] == "paused"
    motors[15].q = .2
    assert card.dispatch("resume", {})["state"] == "running"
    writes = sdk.publish_servo_position.call_count
    card.receive(command(card, values=[.2] + [0.]*9), card.generation)
    assert card.paused and card.error == "arm tracking error"
    assert card.sink.stats()["counters"]["rejected"] == 1
    assert sdk.publish_servo_position.call_count == writes


def test_large_in_range_target_only_advances_one_step_per_frame():
    card, _ = setup_card()
    assert start(card)["state"] == "running"
    card.receive(command(card, values=[1.] * 10), card.generation)
    assert card.last == (servo.STEP,) * 10
    card.tick()
    assert card.frames == 1 and not card.paused


@pytest.mark.parametrize("mode", [0, 3, 7])
def test_reject_801_before_open_and_during_motion(mode, monkeypatch):
    card, _ = setup_card(dry_run=False)
    sdk = Mock(weight=0.)
    factory = Mock(return_value=sdk)
    monkeypatch.setattr(servo, "ArmSdkChannel", factory)
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    ok = card.get_fsm

    def invalid():
        return dict(fsm_id=801, fsm_mode=mode, ts=time.time())

    card.get_fsm = invalid
    assert start_and_confirm(card)["state"] == "error"
    factory.assert_not_called()
    card.get_fsm = ok
    assert card.dispatch("confirm_takeover", {})["owns_arms"]
    card.get_fsm = invalid
    card.receive(command(card), card.generation)
    assert card.paused and not card.frames


def test_shutdown_always_cleans_resources(monkeypatch, caplog):
    card, _ = setup_card(dry_run=False)
    node = card.node
    sdk = Mock(weight=0.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card)["owns_arms"]
    sdk.weight = 1.
    sdk.publish_servo_position.return_value = False
    card.stop()
    assert "shutdown handback failed" in caplog.text
    sdk.close.assert_called_once()
    card.executor.remove_node.assert_called_once_with(node)
    node.destroy_node.assert_called_once()


def test_watchdog_waits_for_new_observation_and_logs_once(caplog):
    card, _ = setup_card()
    start(card)
    card.receive(command(card), card.generation)
    now = card.sink._last_apply_ms
    card.sink._clock = lambda: now
    for _ in range(7):
        now += servo.WATCHDOG_MS
        card.tick()
    assert card.dispatch("info", {})["state"] == "stood_down"
    assert caplog.text.count("holding last target") == 1
    assert caplog.text.count("watchdog escalated") == 1
    card.receive(command(card, seq=2, obs_stamp_ms=card.observation_floor), card.generation)
    assert card.frames == 1
    stamp = card.observation_floor + 1
    card.receive(command(card, seq=3, stamp_ms=stamp, obs_stamp_ms=stamp), card.generation)
    assert card.frames == 2 and card.dispatch("info", {})["state"] == "running"
    assert caplog.text.count("resumed from stood_down") == 1


@pytest.mark.parametrize("peer_name", ["arm", "servo", "servo_eef"])
def test_live_ownership_both_directions(peer_name, monkeypatch):
    card, _ = setup_card(dry_run=False)
    peer = Mock(PREFIX=peer_name)
    guard = servo.ArmOwnership(card, peer, [card])
    sdk = Mock(weight=0.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    args = {"input_topic": "/ik"}
    peer.occupies_arms.return_value = True
    guard.dispatch(card, "config", {"enable_motion": True})
    assert guard.dispatch(card, "start", args)["dry_run"]
    with guard.claim:
        denied = guard.dispatch(card, "confirm_takeover", {})
        assert denied["state"] == "error" and denied["message"] == denied["error"]
    denied = guard.dispatch(card, "confirm_takeover", {})
    assert denied["state"] == "error" and denied["message"] == denied["error"]
    assert peer_name in denied["message"]
    assert not guard.busy()
    peer.occupies_arms.side_effect = lambda: not guard.busy()
    assert guard.dispatch(card, "confirm_takeover", {})["owns_arms"]
    guard.dispatch(card, "pause", {})
    assert guard.busy()
    action = "execute" if peer_name == "arm" else "start"
    denied = guard.dispatch(peer, action, {})
    assert denied["state"] == "error" and denied["message"] == denied["error"]
    assert "arm_servo" in denied["message"]
    peer.dispatch.assert_not_called()
    guard.dispatch(card, "stop", {})
    assert not guard.busy()
    guard.dispatch(peer, action, {})
    peer.dispatch.assert_called_once()


def test_single_topic_only():
    card, _ = setup_card()
    assert card.dispatch("start", {"input_topics": ["/a", "/b"]})["state"] == "error"
    assert card.dispatch("start", {"input_topics": {"in": "/ik"}})["input"] == "/ik"


def test_short_watchdog_hold_recovers_without_new_session(caplog):
    card, _ = setup_card()
    start(card)
    card.receive(command(card), card.generation)
    sink = card.sink
    sink._clock = lambda: sink._last_apply_ms + servo.WATCHDOG_MS
    card.tick()
    assert card.dispatch("info", {})["state"] == "holding"
    card.receive(command(card, seq=2), card.generation)
    assert card.frames == 2 and card.sink is sink
    assert card.dispatch("info", {})["state"] == "running"
    assert "resumed from holding" in caplog.text


def test_no_teleop_gesture_stays_owned_until_confirmed_release():
    import ast
    tree = ast.parse((G1 / "device.py").read_text(encoding="utf-8"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ArmActionPlugin")
    ns = {"_ARM_ID_MAP": {}}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "device.py", "exec"), ns)
    client = Mock()
    client.ExecuteAction.side_effect = [1, 0, 1, 0]
    arm = ns["ArmActionPlugin"]({}, "test", None, client)
    assert not arm.occupies_arms()
    arm.dispatch("execute", {"action_id": 26})
    assert not arm.occupies_arms()
    arm.dispatch("execute", {"action_id": 26})
    assert arm.occupies_arms()
    arm.dispatch("release", {})
    assert arm.occupies_arms()
    arm.dispatch("release", {})
    assert not arm.occupies_arms()

    client.ExecuteAction.side_effect = [TimeoutError("unknown result"), 0]
    with pytest.raises(TimeoutError):
        arm.dispatch("execute", {"action_id": 26})
    assert arm.occupies_arms()
    arm.dispatch("release", {})
    assert not arm.occupies_arms()


def test_skeleton_preserves_names_order_and_unmapped_slots():
    rows = [{"idx": 22}, {"idx": 0, "name": "vendor"}, {"idx": 34}]
    result = skeleton(rows, [1, 0, 0, 0], 42)
    assert result["stamp_ms"] == 42
    assert result["joints"] == [{"idx": 22, "name": "right_shoulder_pitch_joint"},
                                {"idx": 0, "name": "vendor"}, {"idx": 34}]
    assert "name" not in rows[0]


@pytest.mark.parametrize("legacy_dry", [True, False])
def test_only_manual_confirmation_can_take_over(monkeypatch, legacy_dry):
    card, motors = setup_card(dry_run=legacy_dry)
    tool = card.get_tool()
    fields = tool["configSchema"]["properties"]
    assert list(fields) == ["enable_motion"] and fields["enable_motion"]["default"] is False
    schema = tool["inputSchema"]
    assert {"config", "confirm_takeover"}.isdisjoint(schema["x-action-params"])
    action = schema["properties"]["action"]
    assert action["enum"][-1] == "confirm_takeover"
    assert [item["const"] for item in action["oneOf"]] == action["enum"]
    title = action["oneOf"][-1]["title"]
    assert title == "Confirm Takeover of Both Arms (Real Robot)"
    assert title in fields["enable_motion"]["description"]
    sdk = Mock(weight=0.)
    def write(q, weight):
        sdk.weight = weight
        return True
    sdk.publish_servo_position.side_effect = write
    factory = Mock(return_value=sdk)
    monkeypatch.setattr(servo, "ArmSdkChannel", factory)
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    guard = servo.ArmOwnership(card, None, [])
    yes = {"enable_motion": True}
    for invalid in ({"dry_run": False}, {"enable_motion": 1}, {"enable_motion": "true"}):
        assert card.dispatch("config", invalid)["state"] == "error"
    assert card.dispatch("config", yes)["dry_run"]
    assert guard.dispatch(card, "confirm_takeover", {})["state"] == "error"
    assert start(card)["dry_run"]
    old = card.generation
    for _ in range(2):
        assert guard.dispatch(card, "config", yes)["dry_run"]
    for invalid in (yes, {"_trace_id": "agent"}, {"concurrent": False}):
        assert guard.dispatch(card, "confirm_takeover", invalid)["state"] == "error"
    factory.assert_not_called()
    motors[15].q = .2
    result = guard.dispatch(card, "confirm_takeover", {})
    assert result["state"] == "running" and result["owns_arms"] and not result["dry_run"]
    assert guard.busy() and sdk.weight == 1.
    assert guard.dispatch(card, "config", yes)["owns_arms"]
    assert guard.dispatch(card, "confirm_takeover", {})["state"] == "error"
    factory.assert_called_once()
    card.receive(command(card), old)
    assert card.frames == 0
    card.receive(command(card, obs_stamp_ms=card.live_floor), card.generation)
    assert card.frames == 0
    stamp = card.live_floor + 1
    card.receive(command(card, stamp_ms=stamp, obs_stamp_ms=stamp), card.generation)
    assert card.last[0] == pytest.approx(.19)
    result = guard.dispatch(card, "config", {"enable_motion": False})
    assert result["dry_run"] and result["state"] == "running" and not guard.busy()
    assert sdk.weight == 0.
    assert guard.dispatch(card, "confirm_takeover", {})["state"] == "error"
    assert guard.dispatch(card, "config", yes)["state"] == "error"
    assert card.dispatch("stop", {})["dry_run"]
    assert start(card)["dry_run"]
    assert guard.dispatch(card, "confirm_takeover", {})["state"] == "error"
    factory.assert_called_once()


def test_confirmation_rejects_recent_ik_input_and_restores_dry_run_after_failed_fsm():
    card, _ = setup_card()
    card.dispatch("config", {"enable_motion": True})
    start(card)
    card.receive(command(card), card.generation)
    assert "stream" in card.dispatch("confirm_takeover", {})["message"]
    card.last_input_ns -= 300_000_000
    card.get_fsm = lambda: dict(fsm_id=801, ts=time.time())
    with patch.object(servo, "ArmSdkChannel") as sdk:
        result = card.dispatch("confirm_takeover", {})
        assert result["state"] == "error" and "FSM" in result["message"]
        sdk.assert_not_called()
    assert card.dry and not card.paused and card.topic == "/ik"
    assert card.dispatch("info", {})["state"] == "running"


def test_teleop_cannot_claim_during_handback_or_after_failed_release(monkeypatch):
    card, _ = setup_card()
    guard = servo.ArmOwnership(card, None, [])
    sdk = Mock(weight=1.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card)["owns_arms"]
    entered, proceed = threading.Event(), threading.Event()

    def blocked_write(*args, **kwargs):
        entered.set()
        assert proceed.wait(2)
        return False

    sdk.publish_servo_position.side_effect = blocked_write
    worker = threading.Thread(target=card.dispatch, args=("stop", {}))
    worker.start()
    try:
        assert entered.wait(2) and not guard.reserved.is_set()
        assert guard.busy()  # teleop callback must not wait for card.lock
    finally:
        proceed.set()
        worker.join(2)
    assert not worker.is_alive() and card.releasing and guard.busy()
    sdk.publish_servo_position.side_effect = None
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not guard.busy()


def test_failed_switch_to_dry_retains_channel_until_stop_retry(monkeypatch):
    card, _ = setup_card()
    sdk = Mock(weight=1.)
    monkeypatch.setattr(servo, "ArmSdkChannel", Mock(return_value=sdk))
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    assert start_and_confirm(card)["owns_arms"]
    sdk.publish_servo_position.return_value = False
    assert card.dispatch("config", dict(enable_motion=False))["state"] == "error"
    assert card.occupies_arms() and not card.dry
    assert card.dispatch("resume", {})["state"] == "error"
    sdk.publish_servo_position.return_value = True
    assert card.dispatch("stop", {})["dry_run"] and not card.occupies_arms()


def test_enable_motion_never_clears_pause_or_fault():
    card, motors = setup_card()
    card.dispatch("config", {"enable_motion": True})
    start(card)
    with patch.object(servo, "ArmSdkChannel") as sdk:
        card.dispatch("pause", {})
        assert card.dispatch("confirm_takeover", {})["state"] == "error"
        assert card.paused and card.dry
        card.dispatch("resume", {})
        motors[15].q = float("nan")
        card.tick()
        assert card.dispatch("confirm_takeover", {})["state"] == "error"
        assert card.paused and card.dry
        sdk.assert_not_called()


def test_no_gear_or_start_parameter_cannot_grant_permission():
    card, _ = setup_card(dry_run=False)
    with patch.object(servo, "ArmSdkChannel") as sdk:
        assert start(card)["dry_run"]
        assert card.dispatch("confirm_takeover", {})["state"] == "error"
        card.dispatch("stop", {})
        for gear, param in ((False, True), (True, False)):
            card.dispatch("config", {"enable_motion": gear})
            result = card.dispatch("start", {"enable_motion": param})
            assert result["dry_run"] and not result["enable_motion"]
            assert card.dispatch("confirm_takeover", {})["state"] == "error"
            card.dispatch("stop", {})
        sdk.assert_not_called()
