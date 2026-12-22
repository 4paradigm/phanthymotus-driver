"""A3 `loco_servo` card: navi's motus.control/1 velocity stream -> the loco publisher.

Reuses test_device's in-memory MDU transport and fake ROS nodes, so the card
is exercised end to end without ROS: the subscription the canvas would feed,
the shared ControlSink, the hand-over to LocoPlugin's 20 Hz publisher and the
frames that publisher emits.
"""

import json
import math
import time

import pytest

import test_device as td

INPUT_TOPIC = "/actucore/navi/cmd"
VELOCITY_TOPIC = ("/motion/control/locomotion_velocity/"
                  "pb_3Aaimdk_2Eprotocol_2EMotionControlLocomotionVelocityChannel")


def navi(seq, vx=0.0, vy=0.0, wz=0.0, **overrides):
    """One motus.control/1 twist as ActuCore's navi card publishes it."""
    now = int(time.time() * 1000)
    body = {"schema": "motus.control/1", "mode": "twist", "dof": 6,
            "values": [vx, vy, 0.0, 0.0, 0.0, wz],
            "seq": seq, "stamp_ms": now, "ttl_ms": 200, "obs_stamp_ms": now,
            "source": "navi", "priority": 0, "frame": "base_link"}
    body.update(overrides)
    message = td.FakeMsg()
    message.data = json.dumps(body)
    return message


@pytest.fixture
def rig():
    folder = td.tempfile.TemporaryDirectory()
    config = json.loads(json.dumps(td.BASE_CONFIG))
    config["plugins"] = dict(td.FULL_PLUGINS, loco_servo={"enabled": True})
    plugins, transport = td.build_bundle_plugins(config)
    loco = td.find_plugin(plugins, "loco")
    servo = td.find_plugin(plugins, "loco_servo")
    nodes = loco.nodes
    encoder = td.patch.object(nodes, "_encode_pb",
                              side_effect=lambda topic, payload: json.dumps(payload).encode())
    encoder.start()
    yield td.types.SimpleNamespace(
        plugins=plugins, transport=transport, loco=loco, servo=servo, nodes=nodes,
        config=config, folder=folder.name,
        send=lambda message: servo._on_message(message, servo._generation),
        frames=lambda: [json.loads(b"".join(msg.data)) for msg in nodes.locomotion_pub.published],
        wait_until=lambda condition: _wait_until(condition))
    servo.dispatch("stop", {})
    loco.dispatch("stop", {})
    encoder.stop()
    folder.cleanup()


def _wait_until(condition):
    deadline = time.monotonic() + 3
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert condition(), "background operation did not settle"


def _drive(rig, count=6, vx=0.2, wz=0.2, start=1, interval=0.06):
    """A short navi burst: enough commands for the shared clamp to reach the target.

    Spaced wider than the 20 Hz apply floor so every command is applied; a
    denser burst is coalesced to its latest member, as on Tianyi.
    """
    for seq in range(start, start + count):
        rig.send(navi(seq, vx=vx, wz=wz))
        time.sleep(interval)


def _state(rig):
    return rig.servo.dispatch("info", {})


# -- tool contract ------------------------------------------------------------

def test_tool_matches_the_tianyi_loco_servo_contract(rig):
    tool = rig.servo.get_tool()
    assert tool["name"] == "loco_servo" and tool["type"] == "actuator"
    assert tool["x-resource"] == ["base", "leg"] and tool["x-is-dangerous"] is True
    assert tool["x-hooks"] == {"on_interrupt_motion": {"action": "pause"},
                               "on_interrupt_all": {"action": "pause"}}
    assert tool["topic_in"] == [{"topic": INPUT_TOPIC, "format": "control/velocity",
                                 "desc": "motus.control/1 twist [vx,vy,vz,wx,wy,wz]"}]
    actions = tool["inputSchema"]["properties"]["action"]["enum"]
    assert actions == ["start", "stop", "pause", "resume", "info", "config"]
    assert set(tool["x-action-params"]) == set(actions)
    properties = tool["inputSchema"]["properties"]
    # The gear saves its form, then sends it as `action: config` and `start`.
    # A default copied into the action schema would silently undo that save.
    assert properties["dry_run"]["type"] == "boolean" and "default" not in properties["dry_run"]
    assert tool["configSchema"]["properties"]["dry_run"]["default"] is True
    assert properties["speed_preset"]["enum"] == ["slow", "normal", "fast"]


def test_driver_manifest_and_config_list_the_card(rig):
    assert td.load_driver_yaml_cards()["loco_servo"] == "actuator"
    with open(td.DEVICE_DIR / "config.yaml", encoding="utf-8") as handle:
        enabled = td.yaml.safe_load(handle)["plugins"]["loco_servo"]["enabled"]
    assert enabled is True


def test_card_is_withheld_without_the_loco_publisher():
    config = json.loads(json.dumps(td.BASE_CONFIG))
    config["plugins"] = {"loco": {"enabled": True}, "loco_servo": {"enabled": True}}
    with td.missing_ros_module("ros2_plugin_proto.msg"):
        plugins, _ = td.build_bundle_plugins(config)
    assert "loco_servo" not in plugins and "loco" not in plugins
    config["plugins"] = {"loco_servo": {"enabled": True}}
    plugins, _ = td.build_bundle_plugins(config)
    assert "loco_servo" not in plugins


def test_bad_settings_are_refused_when_the_card_is_built():
    for key, value in (("expected_hz", 30), ("expected_hz", 0), ("dry_run", "yes"),
                       ("speed_preset", "turbo"), ("min_vx", -1), ("wz_limit", 0)):
        config = json.loads(json.dumps(td.BASE_CONFIG))
        config["plugins"] = {"loco": {"enabled": True}, "loco_servo": {"enabled": True, key: value}}
        with pytest.raises(ValueError, match=key):
            td.build_bundle_plugins(config)


# -- dry run (the default) ----------------------------------------------------

def test_default_is_dry_run_and_nothing_reaches_the_chassis(rig):
    assert _state(rig)["state"] == "idle"
    started = rig.servo.dispatch("start", {})
    assert started["state"] == "running" and started["dry_run"] is True
    assert started["chassis_reserved"] is True
    time.sleep(0.005)  # commands stamped at the start barrier are dropped, as on Tianyi
    _drive(rig)
    info = _state(rig)
    assert info["counts"]["received"] == 6 and info["counts"]["accepted"] == 6
    assert info["counts"]["dry_run_commands"] == 6 and info["counts"]["published"] == 0
    assert info["last"]["verdict"] == "APPLIED" and info["last"]["dry_run"] is True
    assert info["output"][:2] == [0.2, 0.0] and abs(info["output"][5] - 0.2) < 1e-9
    assert rig.nodes.locomotion_pub.published == []
    assert info["dispatch"]["publisher_running"] is False


def test_frames_from_the_navi_probe_are_accepted(rig):
    # simulate_navi.py reproduces navi's wire format: its own source name,
    # priority 50, a 200 ms TTL, an observation 40 ms older than the command
    # and the control interface repeated on every 50th frame.
    import simulate_navi

    rig.servo.dispatch("start", {})
    time.sleep(0.005)
    descriptor = _state(rig)["control_interface"]
    for seq in range(1_000_001, 1_000_009):
        message = td.FakeMsg()
        message.data = simulate_navi.frame(seq, (0.15, 0.0, 0.0, 0.0, 0.0, 0.2), descriptor)
        rig.send(message)
        time.sleep(0.06)
    rig.wait_until(lambda: _state(rig)["counts"]["received"] == 8)
    info = _state(rig)
    assert info["counts"]["accepted"] == 8 and info["counts"]["rejected"] == 0
    assert info["output"] == [0.15, 0.0, 0.0, 0.0, 0.0, pytest.approx(0.2)]
    first = json.loads(simulate_navi.frame(1, (0.15,) * 0 + (0.0,) * 6))
    assert first["source"] == "mcp__actucore__navi" and first["priority"] == 50
    assert first["ttl_ms"] == 200 and first["stamp_ms"] - first["obs_stamp_ms"] == 40
    assert "control_interface" in first  # seq 1 % 50 == 1
    assert "control_interface" not in json.loads(simulate_navi.frame(2, (0.0,) * 6))


def test_dry_run_declares_the_card_limits_and_touches_no_robot_interface(rig):
    calls = len(rig.transport.calls)
    interface = rig.servo.dispatch("start", {})["control_interface"]
    limits = interface["limits"]
    # Without a firmware reading the card caps apply: forward is the speed
    # preset (0.30), backward and lateral the card's -0.5 and ±0.3, yaw the
    # card's 45 deg/s in rad/s.
    assert limits["lower"][0] == -0.5 and limits["upper"][0] == 0.3
    assert (limits["lower"][1], limits["upper"][1]) == (-0.3, 0.3)
    assert limits["upper"][5] == pytest.approx(0.7853981633974483, abs=1e-4)
    assert limits["lower"][2:5] == limits["upper"][2:5] == [0, 0, 0]
    assert limits["zero_immediate"] is True and interface["dry_run"] is True
    assert interface["rate"] == {"max_hz": 20, "expected_hz": 10.0, "watchdog_ms": 500,
                                 "max_obs_age_ms": 600}
    assert interface["frame"] == "base_link" and interface["force_torque"] is None
    assert len(rig.transport.calls) == calls  # a dry run issues no RPC
    assert rig.servo.dispatch("stop", {}) == {"state": "idle"}


def test_live_start_declares_the_card_limits_narrowed_by_the_firmware(rig):
    rig.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
        "vel_limit_value": {"forward_velocity_limit_min": -0.4, "forward_velocity_limit_max": 0.25,
                            "lateral_velocity_limit_min": -0.5, "lateral_velocity_limit_max": 0.5,
                            "angular_velocity_limit_min": -1.57, "angular_velocity_limit_max": 1.57}}
    interface = rig.servo.dispatch("start", {"dry_run": False})["control_interface"]
    limits = interface["limits"]
    # Forward is the speed preset (0.30) cut to the firmware's 0.25; backward
    # is the card's -0.5 cut to the firmware's -0.4.
    assert limits["lower"][0] == -0.4 and limits["upper"][0] == 0.25
    assert (limits["lower"][1], limits["upper"][1]) == (-0.3, 0.3)
    assert limits["upper"][5] == pytest.approx(0.7853981633974483, abs=1e-4)
    rig.servo.dispatch("stop", {})


def test_commands_outside_the_declared_space_are_rejected(rig):
    rig.servo.dispatch("start", {})
    time.sleep(0.005)
    # Spaced so each one is processed: a back-to-back burst is coalesced to
    # its latest member before validation.
    for message in (navi(1, vx=0.9), navi(2, values=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0]),
                    navi(3, vx=float("nan")), navi(4, frame="world"),
                    navi(5, stamp_ms=int(time.time() * 1000) + 10_000), navi(6, schema="motus.control/2")):
        rig.send(message)
        time.sleep(0.06)
    rig.wait_until(lambda: _state(rig)["counts"]["received"] == 6)
    info = _state(rig)
    assert info["counts"]["rejected"] == 6 and info["counts"]["accepted"] == 0
    assert info["last"]["verdict"] == "REJECTED"  # the schema mismatch was the last one
    assert info["output"] == [0.0] * 6


def test_stale_and_replayed_commands_are_dropped_without_stopping(rig):
    rig.servo.dispatch("start", {})
    time.sleep(0.005)
    _drive(rig, count=2, start=1)
    for message in (navi(1, vx=0.2, wz=0.2),  # replayed seq
                    navi(3, vx=0.2, wz=0.2, obs_stamp_ms=int(time.time() * 1000) - 5_000),
                    navi(4, vx=0.2, wz=0.2, stamp_ms=int(time.time() * 1000) - 5_000)):
        rig.send(message)
        time.sleep(0.06)
    rig.wait_until(lambda: _state(rig)["counts"]["received"] == 5)
    info = _state(rig)
    assert info["counts"]["accepted"] == 2 and info["counts"]["dropped"] == 3
    assert info["output"][0] == 0.1  # two 0.05 steps; the drops issued no stop


def test_turn_cap_and_rotate_only_shape_the_output_without_rejecting(rig):
    rig.servo.dispatch("config", {"rotate_only": True, "wz_limit": 0.3})
    rig.servo.dispatch("start", {})
    time.sleep(0.005)
    _drive(rig, count=8, vx=0.2, wz=0.7)
    info = _state(rig)
    assert info["counts"]["rejected"] == 0 and info["counts"]["accepted"] == 8
    assert info["output"] == [0.0, 0.0, 0.0, 0.0, 0.0, pytest.approx(0.3)]
    assert info["last"]["requested"] == [0.2, 0.0, 0.0, 0.0, 0.0, 0.7]
    assert info["wz_limit"] == 0.3 and info["rotate_only"] is True


def test_speed_preset_changes_only_the_forward_ceiling(rig):
    result = rig.servo.dispatch("config", {"speed_preset": "fast"})
    assert result["ok"] is True
    assert result["vx_limit"] == {"forward": 0.5, "backward": -0.5}
    assert result["limits"]["wz"][1] == pytest.approx(0.7853981633974483, abs=1e-4)
    assert rig.servo.dispatch("config", {"speed_preset": "warp"})["state"] == "error"
    assert rig.servo.dispatch("config", {"linear_acceleration": 0})["state"] == "error"
    assert _state(rig)["speed_preset"] == "fast"


# -- real output through the loco publisher ----------------------------------

def _live(rig, **args):
    result = rig.servo.dispatch("start", {"dry_run": False, **args})
    assert result["state"] == "running" and result["dry_run"] is False
    time.sleep(0.005)
    return result


def test_live_start_needs_motion_state_and_firmware_limits(rig):
    rig.transport.responses["MotionControlActionService/GetAction"] = {
        "info": {"current_action": "MotionControlAction_PASSIVE"}}
    refused = rig.servo.dispatch("start", {"dry_run": False})
    assert refused["state"] == "error" and "loco_servo 需要 MOTION 状态" in refused["error"]
    assert _state(rig)["state"] == "idle" and _state(rig)["chassis_reserved"] is False
    assert rig.servo._subscription is None and rig.frames() == []
    rig.transport.responses.pop("MotionControlActionService/GetAction")
    rig.transport.responses["MotionControlMotionService/GetVelocityLimitValue"] = {
        "vel_limit_value": {"forward_velocity_limit_min": "fast"}}
    refused = rig.servo.dispatch("start", {"dry_run": False})
    assert refused["state"] == "error" and "固件速度限制" in refused["error"]
    assert _state(rig)["state"] == "idle" and rig.frames() == []


def test_live_commands_are_published_as_signed_fractions_of_the_firmware_limits(rig):
    _live(rig)
    _drive(rig)
    rig.wait_until(lambda: any(f["data"]["forward_velocity"] >= 0.2 - 1e-9 for f in rig.frames()))
    frame = rig.frames()[-1]
    # 0.2 m/s against the firmware's +1.0 m/s; 0.2 rad/s = 11.46 deg/s against 1.57 rad/s.
    assert frame["data"]["forward_velocity"] == pytest.approx(0.2, abs=1e-6)
    assert frame["data"]["lateral_velocity"] == 0.0
    assert frame["data"]["angular_velocity"] == pytest.approx(0.2 / 1.57, abs=2e-3)
    assert frame["data"]["mode"] == "MotionControl_LocomotionMode_NAVIGATION"
    assert frame["header"]["control_source"] == "ControlSource_SAFE"
    assert rig.nodes.locomotion_pub.topic == VELOCITY_TOPIC
    info = _state(rig)
    assert info["counts"]["published"] == 6 and info["dispatch"]["publisher_running"] is True
    assert info["dispatch"]["stream_fault"] is None
    # The publisher ramps (0.5 m/s^2 at 20 Hz = 0.025 per frame), so the first
    # frame it sent was already a step, not the full target.
    first = rig.frames()[0]["data"]["forward_velocity"]
    assert 0 < first < 0.2


def test_zero_in_the_stream_stops_and_retires_the_publisher(rig):
    _live(rig)
    _drive(rig)
    rig.wait_until(lambda: any(f["data"]["forward_velocity"] > 0.1 for f in rig.frames()))
    rig.send(navi(50, vx=0.0, wz=0.0))
    rig.wait_until(lambda: not _state(rig)["dispatch"]["publisher_running"])
    assert rig.frames()[-1]["data"]["forward_velocity"] == 0.0
    assert _state(rig)["state"] == "running" and _state(rig)["output"] == [0.0] * 6
    # The next motion restarts the publisher behind a fresh MOTION gate.
    rig.transport.responses["MotionControlActionService/GetAction"] = {
        "info": {"current_action": "MotionControlAction_PASSIVE"}}
    _drive(rig, count=1, start=51)
    rig.wait_until(lambda: _state(rig)["counts"]["received"] == 8)
    info = _state(rig)
    # Six motion commands and the zero reached the chassis; the seventh did not.
    assert info["counts"]["refused"] == 1 and info["counts"]["published"] == 7
    assert info["state"] == "running" and "MOTION" in info["last"]["reason"]
    published = len(rig.frames())
    time.sleep(0.3)
    assert len(rig.frames()) == published  # refused before anything was sent


def test_silence_zeroes_the_stream_and_the_card_keeps_listening(rig):
    _live(rig)
    _drive(rig)
    rig.wait_until(lambda: any(f["data"]["forward_velocity"] > 0.1 for f in rig.frames()))
    rig.wait_until(lambda: _state(rig)["output"] == [0.0] * 6)
    info = _state(rig)
    assert info["state"] == "running" and info["counts"]["holds"] >= 1
    assert info["command_age_ms"] is None
    rig.wait_until(lambda: rig.frames()[-1]["data"]["forward_velocity"] == 0.0)
    # A fresh command resumes without a manual resume, from zero.
    _drive(rig, count=6, start=20)
    rig.wait_until(lambda: _state(rig)["output"][0] == 0.2)


# -- one owner at a time ------------------------------------------------------

def test_loco_move_is_refused_while_the_stream_holds_the_chassis(rig):
    _live(rig)
    _drive(rig)
    refused = rig.loco.dispatch("move", {"vx": 0.1, "duration": 1})
    assert refused["code"] == "BUSY" and "loco_servo" in refused["reason"]
    assert rig.servo.dispatch("pause", {})["state"] == "paused"
    rig.wait_until(lambda: not _state(rig)["dispatch"]["publisher_running"])
    assert rig.loco.dispatch("move", {"vx": 0.1, "duration": 2})["state"] == "accepted"
    blocked = rig.servo.dispatch("resume", {})
    assert blocked["state"] == "error" and "loco 行走尚未停稳" in blocked["error"]
    rig.loco.dispatch("stop_move", {})
    rig.wait_until(lambda: not rig.loco.stream_running())
    assert rig.servo.dispatch("resume", {})["state"] == "running"


def test_dry_run_never_blocks_a_walk(rig):
    rig.servo.dispatch("start", {})
    assert rig.loco.dispatch("move", {"vx": 0.1, "duration": 1})["state"] == "accepted"


def test_posture_change_pauses_the_stream_until_an_explicit_resume(rig):
    _live(rig)
    _drive(rig)
    assert rig.loco.block("mc_mode lie_down") is True
    info = _state(rig)
    assert info["state"] == "paused" and info["yielded_to_explicit_command"] is True
    assert info["paused_reason"] == "mc_mode lie_down" and info["chassis_reserved"] is False
    rig.wait_until(lambda: not rig.loco.stream_running())
    assert rig.frames()[-1]["data"]["forward_velocity"] == 0.0
    _drive(rig, count=3, start=30)
    assert _state(rig)["counts"]["received"] == 6  # paused: nothing is consumed
    assert rig.servo.dispatch("resume", {})["state"] == "error"
    rig.loco.unblock()
    assert rig.servo.dispatch("resume", {})["state"] == "running"
    _drive(rig, count=6, start=40)
    rig.wait_until(lambda: _state(rig)["output"][0] == 0.2)


def test_loco_stop_pauses_the_stream_too(rig):
    _live(rig)
    _drive(rig)
    assert rig.loco.dispatch("stop_move", {}) == {"state": "idle", "stopping": None}
    info = _state(rig)
    assert info["state"] == "paused" and info["paused_reason"] == "loco cancelled_by_request"
    # Resuming is refused until the ramp-down it triggered has finished.
    too_soon = rig.servo.dispatch("resume", {})
    assert too_soon["state"] == "error" and "尚未停稳" in too_soon["error"]
    rig.wait_until(lambda: not rig.loco.stream_running())
    assert rig.servo.dispatch("resume", {})["state"] == "running"


def test_leaving_motion_brakes_the_stream_and_pauses_the_card(rig):
    _live(rig)
    _drive(rig)
    rig.wait_until(lambda: any(f["data"]["forward_velocity"] > 0.1 for f in rig.frames()))
    rig.transport.responses["MotionControlActionService/GetAction"] = {
        "info": {"current_action": "MotionControlAction_DAMPING"}}
    rig.wait_until(lambda: _state(rig)["state"] == "paused")
    info = _state(rig)
    assert "LEFT_MOTION" in info["paused_reason"] and info["chassis_reserved"] is False
    rig.wait_until(lambda: not rig.loco.stream_running())
    assert rig.frames()[-1]["data"]["forward_velocity"] == 0.0


def test_publish_failure_pauses_and_release_the_chassis(rig):
    _live(rig)
    with td.patch.object(rig.nodes, "publish_wrapper", side_effect=RuntimeError("boom")):
        _drive(rig, count=1)
        rig.wait_until(lambda: _state(rig)["state"] == "paused")
    info = _state(rig)
    assert "PUBLISH_FAILED" in info["paused_reason"] and info["chassis_reserved"] is False
    assert rig.loco.walk_conflict() == ""
    assert rig.frames() == []


# -- lifecycle ----------------------------------------------------------------

def test_stop_destroys_the_subscription_and_reports_idle(rig):
    rig.servo.dispatch("start", {})
    assert INPUT_TOPIC in [topic for topic, _ in rig.nodes.core._node.subscriptions]
    assert rig.servo.dispatch("stop", {}) == {"state": "idle"}
    assert INPUT_TOPIC not in [topic for topic, _ in rig.nodes.core._node.subscriptions]
    assert rig.nodes.core._node.destroyed_subscriptions[-1] == INPUT_TOPIC
    assert _state(rig)["state"] == "idle" and _state(rig)["input"] == INPUT_TOPIC
    assert rig.servo.dispatch("pause", {}) == {"state": "idle"}
    assert rig.servo.dispatch("resume", {}) == {"state": "idle"}


def test_start_applies_explicit_settings_and_refuses_a_topic_change(rig):
    assert rig.servo.dispatch("start", {"dry_run": False})["dry_run"] is False
    assert rig.servo.dispatch("start", {"input_topic": "/other/topic"})["state"] == "error"
    assert rig.servo.dispatch("start", {})["dry_run"] is False
    assert rig.servo.dispatch("start", {"speed_preset": "slow"})["speed_preset"] == "slow"
    assert rig.servo.dispatch("start", {"input_topic": "relative/topic"})["state"] == "error"
    assert rig.servo.dispatch("stop", {}) == {"state": "idle"}


def test_config_can_switch_a_running_card_between_dry_run_and_live(rig):
    rig.servo.dispatch("start", {})
    _drive(rig, count=2)
    assert rig.frames() == []
    switched = rig.servo.dispatch("config", {"dry_run": False})
    assert switched["ok"] is True and switched["dry_run"] is False
    rig.wait_until(lambda: switched["dispatch"]["publisher_running"] is False)
    _drive(rig, count=6, start=10)
    rig.wait_until(lambda: any(f["data"]["forward_velocity"] > 0.1 for f in rig.frames()))
    back = rig.servo.dispatch("config", {"dry_run": True})
    assert back["ok"] is True and back["dry_run"] is True
    rig.wait_until(lambda: rig.frames()[-1]["data"]["forward_velocity"] == 0.0)
    rig.wait_until(lambda: not _state(rig)["dispatch"]["publisher_running"])


def test_a_paused_card_does_not_take_the_publisher_when_dry_run_is_switched_off(rig):
    rig.servo.dispatch("start", {})
    rig.servo.dispatch("pause", {})
    switched = rig.servo.dispatch("config", {"dry_run": False})
    assert switched["ok"] is True and switched["dry_run"] is False
    assert switched["state"] == "paused" and switched["dispatch"]["publisher_running"] is False
    assert rig.loco.walk_conflict() == ""
    assert rig.servo.dispatch("resume", {})["state"] == "running"


def test_info_reports_the_diagnostics_navi_and_the_operator_need(rig):
    info = _state(rig)
    assert info["state"] == "idle" and info["input"] == ""
    assert info["vx_limit"] == {"forward": 0.3, "backward": -0.5}
    assert info["limits"] == {"vx": [-0.5, 0.3], "vy": [-0.3, 0.3],
                              "wz": [pytest.approx(-0.7853981633974483, abs=1e-4),
                                     pytest.approx(0.7853981633974483, abs=1e-4)]}
    assert info["firmware_limits"] is None  # read when the card goes live
    assert info["acceleration_limits"] == {"linear_m_s2": 0.5, "angular_rad_s2": math.radians(90)}
    started = rig.servo.dispatch("start", {"dry_run": False})
    assert started["firmware_limits"]["angular"] == [math.degrees(-1.57), math.degrees(1.57)]
    assert started["input_queue"]["active"] is True and started["dispatch"]["worker_alive"] is True
    assert started["dispatch"]["receive_watchdog_ms"] == 500 and started["dispatch"]["max_apply_hz"] == 20
    assert rig.servo.dispatch("stop", {}) == {"state": "idle"}
