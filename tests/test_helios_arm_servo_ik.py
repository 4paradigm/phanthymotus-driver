"""Optional, offline cross-repo test. Add Motus #544 or #549 to PYTHONPATH."""

import json
import math
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rokae.helios.arm_servo import HeliosArmServo
from rokae.helios.device import HeliosJoints
from rokae.helios.feedback import GROUPS, JOINT_NAMES
from test_helios_servo_model import synthetic_urdf


def loopback_ros(monkeypatch):
    """Deliver String messages inline, replaying only latched models to late subscribers."""
    callbacks, latest, latched = {}, {}, set()

    def publisher(kind, topic, qos):
        def publish(msg):
            latest[topic] = msg
            if topic in callbacks:
                callbacks[topic](msg)

        if getattr(qos, "durability", None) == "transient_local":
            assert qos.reliability == "reliable" and qos.depth == 1
            latched.add(topic)
        return SimpleNamespace(publish=publish)

    def subscribe(kind, topic, callback, qos):
        if getattr(qos, "durability", None) == "transient_local":
            assert topic in latched
            callback(latest[topic])
        else:
            assert qos.reliability == "best_effort" and qos.depth == 1
            callbacks[topic] = callback
        return topic

    def node(*args, **kwargs):
        return Mock(create_publisher=publisher, create_subscription=subscribe,
                    destroy_subscription=callbacks.pop)

    qos = SimpleNamespace(QoSProfile=SimpleNamespace, HistoryPolicy=SimpleNamespace(KEEP_LAST="last"),
                          ReliabilityPolicy=SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort"),
                          DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile"))
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=node))
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    return SimpleNamespace(ctx_core=object(), executor_core=Mock(), latest=latest, callbacks=callbacks)


@pytest.fixture(params=[("left", "arm_l"), ("right", "arm_r")], ids=["left", "right"])
def pipeline(monkeypatch, request):
    pytest.importorskip("actucore.plugins.ik", reason="add the Motus checkout with generic IK to PYTHONPATH")
    from actucore.plugins.ik.plugin import IKPlugin

    # The simulated sensor and IK share a stable Unix clock. Host clock steps
    # (e.g. WSL resynchronisation) are separate rejection cases in driver tests.
    epoch_ns = time.time_ns() - time.monotonic_ns()
    monkeypatch.setattr(time, "time_ns", lambda: epoch_ns + time.monotonic_ns())
    monkeypatch.setattr(time, "time", lambda: time.time_ns() / 1e9)
    side, arm = request.param
    ros = loopback_ros(monkeypatch)
    monkeypatch.setattr("rokae.helios.device.fetch_model", lambda *_: synthetic_urdf())
    client, scope = Mock(url="ws://fixture.invalid"), Mock()
    scope.snapshot.return_value = {"available": False}
    joints = HeliosJoints({}, "helios", ros, client, scope)
    card = HeliosArmServo({}, "helios", ros, joints=joints, motion_gate=threading.Lock())
    ik = IKPlugin({}, ros.executor_core)
    monkeypatch.setattr(ik, "_fire_acp_async", Mock())  # Never contact Agent Core.

    names = list(GROUPS[f"{side}_arm"])
    q = [.1, -.5, .1, 1., -.1, -.5, 0.]
    positions = dict(zip(names, q, strict=True))
    sample = [{"name": name, "q": positions.get(name, 0.)} for name in JOINT_NAMES]

    def observe(frame):
        stamp = time.time_ns() // 1_000_000
        client.snapshot.return_value = dict(state="online", available=True, connected=True,
                                            age_ms=0, received_at_ms=stamp, frames_received=frame,
                                            joints=sample)
        joints._publish()

    def tick(seq, pose=None):
        # The 10 Hz encoders stay stationary while the 30 Hz preview moves.
        if (seq - 1) % 3 == 0:
            observe(3 + (seq - 1) // 3)
        stamp = client.snapshot.return_value["received_at_ms"]
        if pose is not None:
            frame = dict(schema="motus.control/1", mode="eef_pose", arm=arm,
                         values=pose, stamp_ms=time.time_ns() // 1_000_000)
            ros.callbacks["/test/eef"](SimpleNamespace(data=json.dumps(frame)))
        ik._tick()
        cmd = json.loads(ros.latest[started["topic"]].data)
        assert cmd["seq"] == seq and cmd["obs_stamp_ms"] == stamp
        assert cmd["dof"] == 7 and cmd["mode"] == "joint_position"
        assert cmd["ttl_ms"] == started["ttl_ms"]
        status = card.dispatch("info", {})
        assert status["accepted"] == seq, (seq, status["state"], status.get("last_input"), status.get("reason"))
        time.sleep(1 / started["rate_hz"])
        if seq % 3 == 0:
            measured = json.loads(ros.latest[session["state_interface"]["topic"]].data)
            assert measured["joint_names"] == names and measured["values"] == q
            assert measured["stamp_ms"] == stamp
        return cmd["values"]

    try:
        joints.start()
        observe(1)
        card.start()
        card.dispatch("config", {"side": side})
        desc = card.dispatch("info", {})["control_interface"]
        topic = joints.get_tools()[0]["topic_out"][0]["topic"]
        started = ik.dispatch("ik", dict(action="start", input_topics=[topic, "/test/eef"],
                                         control_interface=desc))
        assert started["state"] == "running", started
        assert started["base_link"] == "body_link_4"
        assert started["arms"] == {arm: {"tip_link": f"{side}_link_7", "joint_names": names}}
        assert ik.next_command() is None

        observe(2)
        session = card.dispatch("start", {"input_topic": started["topic"]})
        assert session["state"] == "waiting" and session["dry_run"], session
        yield SimpleNamespace(ik=ik, arm=arm, solver=ik._solvers[arm], q=q, tick=tick,
                              info=lambda: card.dispatch("info", {}))
    finally:
        ik.stop()
        card.stop()
        joints.stop()


def test_ik_to_helios_dry_run(pipeline):
    q = pipeline.q
    target = list(pipeline.solver.forward([q[0] + .007, *q[1:]]))
    plan = pipeline.ik.dispatch("ik", dict(action="move_to", arm=pipeline.arm, pose=target))
    assert plan["ok"] and plan["steps"] > 1, plan
    for seq in range(1, plan["steps"] + 1):
        command = pipeline.tick(seq)

    status = pipeline.info()
    assert status["accepted"] == plan["steps"] and status["sent"] == 0, status
    assert status["measured_rad"] == pytest.approx(q)
    assert status["preview_rad"] == pytest.approx(command)
    assert math.dist(pipeline.solver.forward(status["preview_rad"])[:3], target[:3]) < .001
    assert pipeline.ik.next_command() is None


def test_online_eef_reverses_preview_in_one_session(pipeline):
    q = pipeline.q
    offsets = [.003, .006, .009, .012, .012, .012, 0., -.006] + [-.012] * 6
    for seq, delta in enumerate(offsets, 1):
        pose = pipeline.solver.forward([q[0] + delta, *q[1:]])
        command = pipeline.tick(seq, pose)
        if seq == 6:
            assert pipeline.info()["preview_rad"][0] > q[0]

    status = pipeline.info()
    assert status["accepted"] == len(offsets) and status["sent"] == 0, status
    assert status["measured_rad"] == pytest.approx(q)
    assert status["preview_rad"] == pytest.approx(command)
    assert status["preview_rad"][0] < q[0]
