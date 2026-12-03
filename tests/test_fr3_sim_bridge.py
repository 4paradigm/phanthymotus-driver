"""Offline DDS payloads and real ControlSink with a deterministic IPC stand-in."""

import ast
from io import BytesIO
import multiprocessing
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace

import pytest

from common.camera_info import parse
from common.control import Verdict
from common.control.descriptor import SYNC_SCHEMA
from franka.fr3_sim import bridge as sim
from test_fr3_sim_engine import FixtureRenderer, _engine_server, scene  # noqa: F401 (pytest fixture)


class Engine:
    def __init__(self):
        self.wall, self.mono, self.sim_ns = 1_700_000_000_000, 10_000, 0
        self.commands, self.messages = [], []
        self.q, self.dq = [0., 0., 0., -1., 0., 1., 0.], [0.] * 7
        self.grasped = False
        self.stamp_ns = None

    def request(self, op, **args):
        if op == "set_clock_mode":
            return {"mode": args["mode"]}
        if op == "step":
            self.sim_ns += 1_000_000_000  # deliberately > watchdog, independent of wall/steady time
            return {}
        if op == "apply_action":
            self.commands.append(args["action"])
            return {"applied": True}
        assert op == "read_obs"
        return dict(stamp_ns=self.capture_stamp, sim_time_ns=self.sim_ns, q=self.q[:], dq=self.dq[:],
                    images={"top": b"top JPEG fixture", "wrist": b"wrist JPEG fixture"},
                    hand=dict(width=0. if self.grasped else .08, is_grasped=self.grasped,
                              closure=float(self.grasped)))

    @property
    def capture_stamp(self):
        return self.stamp_ns or self.wall * 1_000_000 + 123

    def advance(self, ms):
        self.wall += ms
        self.mono += ms

    def publish(self, topic, payload):
        self.messages.append((topic, payload))

    def history(self, topic):
        return [payload for channel, payload in self.messages if channel == topic]

    def goal_reached(self):
        action = self.commands[-1]
        self.q, self.grasped = action[:7], action[7] >= .35


@pytest.fixture
def rig():
    engine = Engine()
    bridge = sim.SimBridge(engine, engine.publish, clock_mode="stepped",
                           clock=lambda: engine.mono, wall_clock=lambda: engine.wall)

    def tick(ms=72):
        engine.advance(ms)
        bridge.tick()
        return engine.history(sim.READY)[-1]

    return engine, bridge, tick


def command(engine, observation, *, chunk=1, size=1, budget=3_000):
    return dict(schema="motus.control/1", execution_mode="sync_chunk", mode="joint_position",
                dof=8, source="policy", priority=50, session_id="run1", generation=1,
                chunk_id=chunk, seq=1, stamp_ms=engine.wall, ttl_ms=200,
                obs_stamp_ms=observation["stamp_ms"], obs_state=observation["values"],
                chunk=dict(index=0, size=size), chunk_deadline_ms=engine.wall + budget,
                values=[engine.q[0] + .01, *engine.q[1:], 0.])


def test_full_descriptor_matches_servo_source_without_loading_hardware():
    root = Path(sim.__file__).resolve().parents[1] / "fr3"
    namespace = {"SYNC_SCHEMA": SYNC_SCHEMA, "math": __import__("math")}
    for filename, names in (("hardware.py", {"JOINT_LOWER", "JOINT_UPPER", "JOINT_MARGIN"}),
                            ("device.py", {"JOINT_NAMES"}),
                            ("servo.py", {"JOINT_NAMES", "LOWER", "UPPER", "HZ", "ARM_SPEED"})):
        tree = ast.parse((root / filename).read_text())
        statements = [node for node in tree.body if isinstance(node, ast.Assign) and
                      any(isinstance(child, ast.Name) and child.id in names
                          for target in node.targets for child in ast.walk(target))]
        if filename == "device.py":
            exec(compile(ast.Module(statements, type_ignores=[]), filename, "exec"), namespace)
            namespace["ARM_NAMES"] = namespace["JOINT_NAMES"]
        else:
            if filename == "servo.py":
                statements += [node for node in tree.body if isinstance(node, ast.FunctionDef)
                               and node.name == "build_descriptor"]
            exec(compile(ast.Module(statements, type_ignores=[]), filename, "exec"), namespace)
    assert sim.build_descriptor() == namespace["build_descriptor"]("fr3_sim", "servo")


def test_ready_and_both_cameras_share_capture_epoch_without_replay(rig):
    engine, bridge, tick = rig
    assert tick()["stationary"] is False
    ready = tick()
    assert ready["ready"] is True and ready["stationary"] is True and ready["holder"] is None
    state = engine.history(sim.STATE)[-1]
    assert ready["stamp_ms"] == state["stamp_ms"] == engine.wall
    assert state["sim_time_ns"] == 2_000_000_000
    for topic in sim.CAMERAS.values():
        assert engine.history(topic)[-1][0] == state["stamp_ns"] == engine.capture_stamp
    engine.stamp_ns = engine.capture_stamp
    assert tick() == ready
    engine.stamp_ns = None
    assert tick()["seq"] == ready["seq"] + 1
    metadata = sim.describe()
    assert [parse(info).id for info in metadata["camera_info"]] == [
        entry["camera_id"] for entry in metadata["camera_map"]]


def test_complete_two_step_chunk_releases_holder_without_sim_time_watchdog(rig):
    engine, bridge, tick = rig
    tick()
    first = command(engine, tick(), size=2)
    assert bridge.submit(first).applied
    held = tick()
    assert held["holder"] == "policy" and not held["ready"] and engine.commands == []
    assert bridge.submit(first).verdict is Verdict.DROPPED
    second = dict(first, seq=2, stamp_ms=engine.wall, chunk=dict(index=1, size=2),
                  values=[.02, *first["values"][1:]])
    assert bridge.submit(second).applied
    assert not tick()["stationary"]
    assert engine.commands == [first["values"]]
    engine.goal_reached()
    tick()
    tick()
    assert engine.commands == [first["values"], second["values"]]
    engine.goal_reached()
    tick()
    done = tick()
    assert done["ready"] and done["stationary"] and done["holder"] is None
    assert engine.history(sim.RECEIPT)[-1]["status"] == "completed"
    assert bridge.submit(second).verdict is Verdict.DROPPED


@pytest.mark.parametrize("failure", ["deadline", "watchdog", "bounds", "dispatch_drift"])
def test_fault_holds_then_releases_lease_only_after_fresh_stationary_proof(rig, failure):
    engine, bridge, tick = rig
    tick()
    first = command(engine, tick(), size=1 if failure == "dispatch_drift" else 2,
                    budget=90 if failure == "deadline" else 3_000)
    assert bridge.submit(first).applied
    if failure == "deadline":
        tick(90)
    elif failure == "watchdog":
        engine.advance(499)
        duplicate = dict(first, stamp_ms=engine.wall)
        assert bridge.submit(duplicate).verdict is Verdict.DROPPED
        tick(1)
    elif failure == "bounds":
        engine.advance(72)
        step = dict(first, seq=2, stamp_ms=engine.wall, chunk=dict(index=1, size=2),
                    values=[3., *first["values"][1:]])
        assert bridge.submit(step).verdict is Verdict.REJECTED
        tick()
    else:
        engine.q[0] += .04
        tick()
        tick()
    assert engine.commands == [None]
    assert not engine.history(sim.RECEIPT)
    ready = tick()
    receipt, = engine.history(sim.RECEIPT)
    assert receipt["status"] == "aborted" and receipt["stationary"] and receipt["reason"]
    assert ready["holder"] is None and ready["ready"]
    next_chunk = command(engine, ready, chunk=2) | {"seq": 3}
    if failure == "dispatch_drift":
        assert bridge.submit(next_chunk).verdict is Verdict.DROPPED  # explicit epoch invalidation
    assert bridge.submit(next_chunk | {"generation": 2}).applied


def test_first_step_drift_and_non_sync_never_create_receipt_or_apply(rig):
    engine, bridge, tick = rig
    stale = tick()
    ready = tick()
    assert bridge.submit(command(engine, ready) | {"execution_mode": "continuous"}).verdict is Verdict.REJECTED
    engine.q[0] += .04
    tick()
    assert bridge.submit(command(engine, stale)).verdict is Verdict.DROPPED
    assert engine.commands == [] and engine.history(sim.RECEIPT) == []


def test_cross_process_bridge_completes_with_measured_joints_and_both_jpegs(scene):
    from franka.fr3_sim.ipc import Client

    image = pytest.importorskip("PIL.Image")
    # Horizontal hinge axes give gravity a lever arm; dry friction is on the arm joints.
    scene.write_text(scene.read_text().replace('gravity="0 0 0"', 'gravity="0 0 -9.81"')
                     .replace('<joint name="fr3_joint', '<joint axis="0 1 0" frictionloss=".01" name="fr3_joint')
                     .replace('</worldbody>', '<body name="prop" pos="3 0 2"><freejoint/>'
                              '<geom size=".02" mass=".1"/></body></worldbody>')
                     .replace('-.78 0 0"', '-.78 0 0 3 0 2 1 0 0 0"'))
    from franka.fr3_sim.engine import _load_model
    import mujoco

    model = _load_model(mujoco, scene, 'top', 'wrist', 32, 24)
    assert model.body_gravcomp[model.body('hand_hand').id] == 1
    assert model.body_gravcomp[model.body('prop').id] == 0
    frames = {}
    receipts = []

    def publish(topic, payload):
        frames[topic] = payload
        if topic == sim.RECEIPT:
            receipts.append(payload)

    with tempfile.TemporaryDirectory(prefix="fr3-bridge-", dir="/tmp") as root:
        path = Path(root) / "engine.sock"
        proc = multiprocessing.get_context("spawn").Process(target=_engine_server, args=(path, scene))
        proc.start()
        client = None
        try:
            startup = time.monotonic() + 5
            while True:
                try:
                    client = Client(path, timeout=2)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if not proc.is_alive() or time.monotonic() >= startup:
                        raise
                    time.sleep(.01)  # startup only; requests are never retried

            steady = 10_000
            bridge = sim.SimBridge(client, publish, clock_mode="stepped", steps_per_tick=100,
                                   clock=lambda: steady)
            for _ in range(20):
                bridge.tick()
                if frames.get(sim.READY, {}).get("ready"):
                    break
                time.sleep(.002)  # capture timestamp must advance at millisecond precision
            ready = frames[sim.READY]
            assert ready["ready"] and ready["stationary"]
            initial = ready["values"]
            sample = SimpleNamespace(q=initial[:7], wall=bridge.wall_clock())
            first = command(sample, ready, size=2)
            assert bridge.submit(first).applied
            steady += 72  # nominal command interval, independent of model time
            goal = [initial[0] + .02, *initial[1:]]
            second = first | {"seq": 2, "stamp_ms": bridge.wall_clock(),
                              "chunk": {"index": 1, "size": 2}, "values": goal}
            assert bridge.submit(second).applied
            for _ in range(60):
                steady += 72
                time.sleep(.002)
                bridge.tick()
                if receipts:
                    break
            receipt, = receipts
            assert receipt["status"] == "completed" and receipt["stationary"]
            final = frames[sim.STATE]
            assert final["values"] == pytest.approx(goal, abs=.002)
            assert final["values"][0] - initial[0] > .015  # observed physics, not setpoint echo
            assert receipt["stamp_ms"] == final["stamp_ms"]
            assert final["sim_time_ns"] > 500_000_000 and frames[sim.READY]["holder"] is None
            for camera, value in (("top", 35), ("wrist", 215)):
                stamp, jpeg = frames[sim.CAMERAS[camera]]
                assert stamp == final["stamp_ns"]
                decoded = image.open(BytesIO(jpeg))
                assert decoded.format == "JPEG" and decoded.size == (32, 24)
                assert decoded.getpixel((0, 0)) == (value,) * 3
            client.request("close")
            proc.join(5)
            assert proc.exitcode == 0
        finally:
            if client is not None:
                client.close()
            if proc.is_alive():
                proc.terminate()
                proc.join(5)


def test_deadband_command_completes_after_holding_a_partial_grasp(scene):
    from franka.fr3_sim.engine import Engine

    pytest.importorskip('PIL.Image')
    wall = 1_700_000_000_000
    engine = Engine(scene, width=32, height=24, renderer_factory=FixtureRenderer,
                    now_epoch_ns=lambda: wall * 1_000_000)
    frames = {}

    def tick():
        nonlocal wall
        wall += 72
        bridge.tick()

    try:
        bridge = sim.SimBridge(SimpleNamespace(request=engine.handle), frames.__setitem__,
                               clock_mode='stepped', steps_per_tick=100,
                               clock=lambda: wall, wall_clock=lambda: wall)
        q = engine.read_obs()['q']
        engine.apply_action([*q, 1.])
        # Interrupt at a measured 60 mm opening, before the grasp-on threshold.
        engine.data.qpos[engine.finger_qpos] = .03
        engine.apply_action(None)
        for _ in range(3):
            tick()
        ready = frames[sim.READY]
        assert ready['ready'] and ready['values'][7] == pytest.approx(.25)
        move = command(SimpleNamespace(q=q, wall=wall), ready) | {'values': [*q, .25]}
        assert bridge.submit(move).applied
        for _ in range(40):
            tick()
            if sim.RECEIPT in frames:
                break
        assert frames[sim.RECEIPT]['status'] == 'completed'
        assert frames[sim.STATE]['values'][7] == pytest.approx(0., abs=.0125)
    finally:
        engine.close()
