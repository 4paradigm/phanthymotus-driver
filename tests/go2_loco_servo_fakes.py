"""Shared fakes for the Go2 loco_servo tests. No robot, ROS or Unitree SDK."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "unitree" / "go2"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

AGILE = 100
DAMPING = 1001
STAND_LOCK = 1002


def load_loco_servo():
    sys.path.insert(0, str(BUNDLE))
    try:
        spec = importlib.util.spec_from_file_location("go2_loco_servo", BUNDLE / "loco_servo.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules["go2_loco_servo"] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(BUNDLE))


loco_servo = load_loco_servo()


def device_classes(*names):
    """Classes and tables from device.py, without importing rclpy or the SDK."""
    source = (BUNDLE / "device.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    body = [n for n in tree.body
            if (isinstance(n, ast.ClassDef) and n.name in names)
            or (isinstance(n, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id in ("_GO2_STATE_CODES", "_GO2_MOVABLE_FSM",
                                                     "_GO2_LOCKED_FSM", "POSTURE_MAX_AGE_S")
                for t in n.targets))]
    ns = {"threading": threading, "math": math, "time": time}
    exec(compile(ast.Module(body=body, type_ignores=[]), "device.py", "exec"), ns)
    return ns


class FakeProxy:
    """Stands in for RpcProxy. Records instead of moving."""

    def __init__(self, move_ret=0, stop_ret=0):
        self.moves = []
        self.move_timeouts = []
        self.stops = 0
        self.stop_timeouts = []
        self.move_ret = move_ret
        self.stop_ret = stop_ret

    def Move(self, vx, vy, vyaw, timeout=15.0):
        self.moves.append((vx, vy, vyaw))
        self.move_timeouts.append(timeout)
        if isinstance(self.move_ret, Exception):
            raise self.move_ret
        return self.move_ret

    def StopMove(self, timeout=15.0):
        self.stops += 1
        self.stop_timeouts.append(timeout)
        return self.stop_ret


class FakeState:
    """loco_state's posture checks, driven by an FSM code and age."""

    def __init__(self, code=AGILE, age=0.05):
        self.code = code
        self.age = age
        ns = device_classes("LocoStatePlugin")
        self._plugin = ns["LocoStatePlugin"].__new__(ns["LocoStatePlugin"])
        self._plugin.latest_fsm = lambda: (self.code, self.age)

    def standing_problem(self):
        return self._plugin.standing_problem()

    def legs_locked(self):
        return self._plugin.legs_locked()


class FakeLoco:
    def __init__(self, moving=False):
        self.moving = moving
        self.servo = None

    def attach_servo(self, servo):
        self.servo = servo

    def is_moving(self):
        return self.moving


class Running(loco_servo.LocoServoPlugin):
    """A card whose subscription is faked, so start() works without ROS."""

    def _open(self, topic):
        self._node = object()
        self._ticker = object()

    def _close(self, node, ticker):
        pass


def card(proxy=None, state=None, loco=None, **config):
    config.setdefault("dry_run", False)
    return Running(config, "go2", executor=object(), proxy=proxy or FakeProxy(),
                   loco_plugin=loco, state_source=state or FakeState())


def started(**kw):
    c = card(**kw)
    assert c.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "ready"
    return c


def command(values, seq=1, ttl_ms=200, stamp_ms=None):
    stamp_ms = int(time.time() * 1000) + 1 if stamp_ms is None else stamp_ms
    return {"schema": "motus.control/1", "seq": seq, "stamp_ms": stamp_ms,
            "obs_stamp_ms": stamp_ms, "ttl_ms": ttl_ms, "source": "test",
            "priority": 50, "mode": "twist", "dof": 6, "values": list(values)}


class Msg:
    def __init__(self, payload):
        self.data = json.dumps(payload)


def send(c, values, seq=1, **kw):
    # Commands are stamped after the start/resume barrier, as navi's are.
    time.sleep(0.002)
    c._on_message(Msg(command(values, seq=seq, **kw)))


def walk_then_lock(**kw):
    proxy, state = FakeProxy(), FakeState()
    c = started(proxy=proxy, state=state, **kw)
    send(c, [0.3, 0, 0, 0, 0, 0])
    state.code = STAND_LOCK
    return c, proxy, state
