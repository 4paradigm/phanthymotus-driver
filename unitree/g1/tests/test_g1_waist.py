"""Offline G1 waist tests. Real bundle routing, controller and arm_sdk writer."""
from __future__ import annotations

import ast
from http.server import BaseHTTPRequestHandler
import io
import json
import math
from pathlib import Path
import queue
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

G1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(G1.parents[1]))
from common import lifecycle
from unitree.g1 import arm_sdk, arm_stream, waist
from unitree.g1.loco_relative_move import LocoRelativeMovePlugin
from unitree.g1.loco_servo import G1LocoServoPlugin, pause_loco_servo


def load_class(filename, name, *, methods=None, **env):
    tree = ast.parse((G1 / filename).read_text(encoding="utf8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
    if name != "G1DeviceBundle":
        keep = set(methods or ())
        node.body = [n for n in node.body if isinstance(n, ast.FunctionDef)
                     and (n.name.endswith("_tool") or n.name == "_tool_def" or n.name in keep)]
    exec(compile(ast.Module(body=[node], type_ignores=[]), filename, "exec"), env)
    return env[name]


def load_handler(bundle):
    tree = ast.parse((G1 / "main.py").read_text(encoding="utf8"))
    node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "make_handler")
    env = {"BaseHTTPRequestHandler": BaseHTTPRequestHandler, "json": json,
           "_bundle": bundle, "print": lambda *a, **k: None}
    exec(compile(ast.Module(body=[node], type_ignores=[]), "main.py", "exec"), env)
    return env["make_handler"]()


class _ResponseWriter(io.BytesIO):
    def __init__(self, *, before_write=None, before_body=None, write_error=None):
        super().__init__()
        self.before_write = before_write
        self.before_body = before_body
        self.write_error = write_error
        self.writes = 0

    def write(self, data):
        self.writes += 1
        if self.writes == 1 and self.before_write:
            self.before_write()
        if self.writes == 2 and self.before_body:
            self.before_body()
        if self.write_error is not None:
            raise self.write_error
        return super().write(data)


def post_mcp(bundle, tool, arguments, *, before_write=None, before_body=None, write_error=None):
    handler_cls = load_handler(bundle)
    raw = json.dumps({
        "jsonrpc": "2.0", "id": 1, "method": "tools/call",
        "params": {"name": tool, "arguments": arguments},
    }).encode()
    writer = _ResponseWriter(before_write=before_write, before_body=before_body,
                             write_error=write_error)
    handler = handler_cls.__new__(handler_cls)
    handler.path = "/mcp"
    handler.requestline = "POST /mcp HTTP/1.1"
    handler.request_version = "HTTP/1.1"
    handler.client_address = ("127.0.0.1", 0)
    handler.headers = {"Content-Length": str(len(raw))}
    handler.rfile = io.BytesIO(raw)
    handler.wfile = writer
    handler.do_POST()
    _, body = writer.getvalue().split(b"\r\n\r\n", 1)
    rpc = json.loads(body)
    if "error" in rpc:
        return rpc
    return json.loads(rpc["result"]["content"][0]["text"])


Bundle = load_class("main.py", "G1DeviceBundle", _lifecycle=lifecycle, print=lambda *a, **k: None)
ARMS = (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
POSE = tuple(i / 100 for i in ARMS)


class Peer:
    def __init__(self, name, *, resource=None, tool_type="actuator", include_schema=True):
        self.PREFIX = name
        self.resource = resource
        self.tool_type = tool_type
        self.include_schema = include_schema
        self.calls = []
        self.on_call = None

    def get_tool(self):
        definition = {"name": self.PREFIX, "type": self.tool_type}
        if self.include_schema:
            schema = {"type": "object", "properties": {}}
            if self.resource is not None:
                schema["x-resource"] = self.resource
            definition["inputSchema"] = schema
        return definition

    def dispatch(self, action, args):
        self.calls.append(action)
        if self.on_call:
            self.on_call()
        return {"ret": 0}

    def start(self):
        pass

    def stop(self):
        self.calls.append("shutdown")


class World:
    def __init__(self, test):
        self.test = test
        self.now = 10.
        self.low_age = self.fsm_age = 0.
        self.fsm_id, self.mode = 500, 0
        self.motors = [NS(q=i/100, dq=0., mode=int(i in (*ARMS, 12))) for i in range(35)]
        self.motors[12].q = 0.
        self.imu = NS(rpy=[0., 0., 0.])
        self.frames, self.attempts, self.events = [], [], []
        self.matches = True
        self.writer = NS(_Writer__publication_matched_count=1)
        self.external = 0.
        self.available = True
        self.track = True
        self.wait_for = self.gate = self.hook = None
        self.before_open = self.before_read = None
        self.fail = lambda yaw, weight: False
        self.notices = queue.Queue()
        self.notify_gate = None
        self.clients = {n: Peer(n) for n in (*waist.ALLOWED, "smart_motion", "loco_state")}
        loco = self.clients["loco"]
        loco.set_loco_servo = lambda servo: test.assertIs(servo, self.clients["loco_servo"])
        loco.is_base_available = lambda: {"available": self.available}
        loco.pause_streaming = lambda: self.clients["loco_servo"].dispatch("pause", {})
        loco.stop_base = lambda: loco.dispatch("stop_move", {})
        self.clients["loco_state"].node = NS(get_fsm=self.fsm)
        self.low = NS(snapshot=self.snapshot, start=lambda: None, stop=lambda: self.events.append("low_stop"))
        arm = self.clients["arm"]
        arm._stream = None
        arm.occupies_arms = lambda: bool(arm._stream.status()["ownership_held"]) if arm._stream is not None else False
        arm.observes_arm_sdk = lambda: bool(arm._stream.observes_arm_sdk) if arm._stream is not None else False
        for name in ("servo", "servo_eef"):
            servo = self.clients[name]
            servo.occupied = False
            servo.occupies_arms = lambda s=servo: s.occupied
        self.teleop = Peer("teleop_control", resource=["arm_l", "arm_r"])
        self.teaching = Peer("g1_teaching", resource=["arm_l", "arm_r"])
        device = NS(LocoPlugin=lambda *a, **k: loco, LocoStatePlugin=lambda *a: self.clients["loco_state"],
                    StatePlugin=object, ArmActionPlugin=lambda *a: arm, _loco_acp_notify=None)
        modules = {
            # A legacy mount now also registers the dry chassis stream. Use
            # this world's existing peer instead of opening a hardware client.
            "loco_servo": NS(create_servo_client=lambda *a: None,
                             G1LocoServoPlugin=lambda *a, **k: self.clients["loco_servo"]),
            "unitree_sdk2py.g1.loco.g1_loco_client": NS(LocoClient=object),
            "device": device, "low_state": NS(LowStateSource=lambda: self.low),
            "waist": waist, "arm_stream": arm_stream, "arm_sdk": arm_sdk,
            "servo": NS(G1ServoPlugin=lambda *a, **k: self.clients["servo"]),
            "servo_eef": NS(G1ServoEefPlugin=lambda *a, **k: self.clients["servo_eef"]),
            "motion_control": NS(MotionControl=lambda *a: None),
            "teleop_control": NS(TeleopControl=lambda *a, **k: self.teleop),
            "teleop_bus": NS(TeleopBus=lambda *a: None),
            "teaching": NS(teaching_plugin=lambda *a: self.teaching),
            "playback_speed": NS(PlaybackSpeedCard=lambda *a: Peer("motion_speed_control")),
            "unitree_sdk2py.core.channel": NS(ChannelPublisher=self.publisher),
            "unitree_sdk2py.idl.unitree_hg.msg.dds_": NS(LowCmd_=object),
            "unitree_sdk2py.idl.default": NS(unitree_hg_msg_dds__LowCmd_=self.message),
            "unitree_sdk2py.utils.crc": NS(CRC=lambda: NS(Crc=lambda m: 123)),
        }
        for context in (patch.dict(sys.modules, modules), patch.object(waist, "time", self),
                        patch.object(arm_sdk, "time", self), patch.object(waist, "acp_notify", self.notify),
                        patch.object(waist, "FeedbackSubscriber", self.subscriber)):
            context.start()
            test.addCleanup(context.stop)
        config = {n: {"enabled": True} for n in ("loco", "arm", "servo", "servo_eef", "waist")}
        config["smart_motion"] = {"enabled": False}
        self.bundle = Bundle(dict(plugins=config, teleop_control={"enabled": True}), "g1", None,
                             None, None, None, None, smart_motion=object())
        self.card = self.bundle._waist
        self.stream = arm._stream
        self.point = LocoRelativeMovePlugin({}, NS(), None)
        self.point.cancel_and_stop = self.stop_point
        self.point.dispatch = self.clients["loco_relative_move"].dispatch
        self.bundle._point_card = self.card.point = self.point
        self.bundle._plugins.extend(p for p in self.clients.values() if p not in self.bundle._plugins)
        test.addCleanup(self.cleanup)

    def stop_point(self):
        self.point.active = None
        self.events.append("point_stop")
        return {"ret": 0}

    def cleanup(self):
        job = self.card.job
        if self.notify_gate:
            self.notify_gate.set()
        self.card.cancel()
        self.resume()
        if job and job.worker:
            job.worker.join(2)
            self.test.assertFalse(job.worker.is_alive())

    def call(self, action, tool="waist", **args):
        result = self.bundle.dispatch(tool, dict(action=action, **args))
        if isinstance(result, dict) and result.get("action_id"):
            self.card.response_sent(result["action_id"])
        return result

    def turn(self, yaw=10, **extra):
        return self.call("turn", yaw_deg=yaw, confirm=True, **extra)

    def monotonic(self):
        return self.now

    def monotonic_ns(self):
        return round(self.now * 1e9)

    def time(self):
        # 墙上时钟相对单调时钟带固定大偏移，两种时钟混用会立刻暴露。
        return 1_700_000_000.0 + self.now

    def sleep(self, seconds):
        self.now += seconds
        if self.hook:
            self.hook()

    def snapshot(self):
        return NS(message=NS(motor_state=self.motors, imu_state=self.imu),
                  sampled_ns=self.monotonic_ns() - self.low_age * 1e9)

    def fsm(self):
        return dict(fsm_id=self.fsm_id, fsm_mode=self.mode, ts=self.time()-self.fsm_age)

    def subscriber(self, topic, dtype):
        self.events.append(("observe", topic))
        def read(timeout):
            self.sleep(timeout)
            if self.before_read:
                self.before_read()
            msg = self.message()
            msg.motor_cmd[29].q = self.external
            return msg
        return NS(Init=lambda: None, Read=read, Close=lambda: self.events.append("observed"))

    def publisher(self, topic, dtype):
        self.events.append(("publisher", topic))
        def init():
            if self.before_open:
                self.before_open()
        return NS(Init=init, Write=self.write, Close=lambda: self.events.append(("closed", self.now)),
                  _ChannelPublisher__channel=NS(_Channel__writer=self.writer))

    @staticmethod
    def message():
        return NS(motor_cmd=[NS(q=0., kp=0., kd=0.) for _ in range(35)])

    def write(self, msg, timeout=None):
        motors = msg.motor_cmd
        yaw, weight = motors[12].q, motors[29].q
        self.attempts.append((self.now, yaw, weight, timeout))
        if timeout and not self.matches:
            self.sleep(timeout)
            return False
        if self.fail(yaw, weight):
            return False
        if not self.frames:
            self.gains = {i: (m.kp, m.kd) for i, m in enumerate(motors) if m.kp}
        frame = NS(t=self.now, yaw=yaw, weight=weight, arms=tuple(motors[i].q for i in ARMS))
        self.frames.append(frame)
        if self.track:
            self.motors[12].q = yaw
        if self.wait_for and self.wait_for(frame):
            gate = self.gate
            self.wait_for = None
            self.paused.set()
            if not gate.wait(3):
                raise RuntimeError("test gate timeout")
        return True

    def pause_at(self, predicate):
        self.paused = threading.Event()
        self.gate = threading.Event()
        self.wait_for = predicate

    def wait(self):
        self.test.assertTrue(self.paused.wait(2), self.call("info"))

    def resume(self, until=None):
        gate = self.gate
        if until:
            self.pause_at(until)
        if gate:
            gate.set()
        if until:
            self.wait()

    def notify(self, ident, status, result, **kwargs):
        if self.notify_gate:
            self.notify_gate.wait(2)
        self.notices.put((ident, status, result, kwargs, threading.current_thread()))

    def terminal(self, reply, status, *, busy=False, retries=2):
        self.test.assertTrue(reply.get("accepted"), reply)
        ident, actual, result, options, thread = self.notices.get(timeout=2)
        self.test.assertEqual((ident, actual), (reply["action_id"], status), result)
        self.test.assertEqual(options["tool"], "waist")
        self.test.assertTrue(options["verify_ack"])
        self.test.assertEqual(options["retries"], retries)
        self.test.assertIs(result["busy"], busy)
        self.test.assertNotEqual(thread, threading.current_thread())
        self.test.assertFalse(thread.daemon)
        return result

    def held(self, angle=10):
        self.pause_at(lambda f: self.card.state["state"] == "held")
        reply = self.turn(angle, keep=True, duration_s=.5)
        result = self.terminal(reply, "completed")
        self.wait()
        return result

    def shutdown(self):
        job = self.card.job
        thread = threading.Thread(target=self.bundle.stop_all)
        thread.start()
        self.test.assertTrue(job.cancel.wait(1))
        self.resume()
        thread.join(2)
        self.test.assertFalse(thread.is_alive())


class WaistTest(unittest.TestCase):
    def world(self):
        world = World(self)
        world.call("start")
        return world

    def assert_release(self, w):
        self.assertTrue(w.frames)
        self.assertEqual([f.weight for f in w.frames[-5:]], [0.] * 5)
        self.assertTrue(all(f.arms == POSE for f in w.frames))
        self.assertIn(("closed", w.frames[-1].t), w.events)

    def assert_profile(self, frames):
        rates = [abs(b.yaw-a.yaw)/(b.t-a.t) for a, b in zip(frames, frames[1:])]
        self.assertLessEqual(max(rates), .60000001)
        self.assertGreater(max(rates), .59)

    def test_schema_disabled_and_parameters(self):
        w = World(self)
        w.bundle.start_all()
        schema = w.card.get_tool()["inputSchema"]
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"turn", "center", "stop_move", "status", "info", "start", "stop"})
        self.assertNotIn("roll_deg", schema["properties"])
        self.assertIs(schema["x-is-dangerous"], True)
        self.assertEqual(schema["x-resource"], ["base", "waist", "arm_l", "arm_r"])
        self.assertEqual(schema["x-completion"], {"actions": ["turn", "center"], "timeout": 120})
        self.assertEqual(schema["x-hooks"], {k: {"action": "stop_move"} for k in
                                             ("on_interrupt_motion", "on_interrupt_all")})
        rule, = schema["allOf"]
        self.assertEqual(rule["if"]["properties"]["action"]["enum"], ["turn"])
        self.assertEqual(rule["then"]["required"], ["confirm"])
        self.assertIs(rule["then"]["properties"]["confirm"]["const"], True)
        for key, limits in (("yaw_deg", (-145, 145, 0)), ("duration_s", (.5, 10, 1.5)), ("hold_s", (0, 10, 1))):
            self.assertEqual(tuple(schema["properties"][key][k] for k in ("minimum", "maximum", "default")), limits)
        self.assertIs(schema["properties"]["keep"]["default"], False)
        self.assertEqual(w.turn()["error"], "腰部卡已停用")
        w.call("start")
        for confirm in ({}, {"confirm": 1}, {"confirm": False}, {"confirm": "true"}):
            self.assertIn("confirm=true", w.call("turn", yaw_deg=10, **confirm)["error"])
        for angle in (0, 145.01, -145.01, True, math.nan, "10"):
            self.assertIn("error", w.turn(angle))
        for params in (dict(duration_s=.49), dict(duration_s=11), dict(hold_s=-1), dict(hold_s=11), dict(keep=1), dict(keep=None)):
            self.assertIn("error", w.turn(**params))
        self.assertFalse(w.call("center")["accepted"])
        w.call("stop")
        self.assertIn("停用", w.turn()["error"])
        self.assertEqual(w.attempts, [])

    def test_admission_rejects_before_pause_or_write(self):
        w = self.world()
        for i in (12, *ARMS, 13, 14, 20, 21, 27, 28):
            with self.subTest(motor=i), patch.object(w.motors[i], "mode", 1-w.motors[i].mode):
                self.assertIn("23", w.turn()["error"])
        for i in (12, *ARMS):
            with patch.object(w.motors[i], "dq", -.101):
                self.assertIn("运动", w.turn()["error"])
        for obj, attr, value, reason in (
                (w, "low_age", .101, "LowState"), (w, "fsm_age", .101, "FSM"),
                (w, "fsm_id", 801, "500"), (w, "mode", 1, "fsm_mode"),
                (w.imu, "rpy", [0., -.15, 0.], "倾斜"), (w.imu, "rpy", [math.nan, 0, 0], "无效"),
                (w.motors[26], "q", math.inf, "无效"), (w, "external", .01, "rt/arm_sdk"),
                (w, "available", False, "底盘"), (w.stream, "session_id", "teaching", "示教"),
                (w.stream, "_legacy_pending", True, "arm release"),
                (w.clients["servo"], "occupied", True, "servo"),
                (w.clients["servo_eef"], "occupied", True, "servo_eef")):
            with self.subTest(attr=attr), patch.object(obj, attr, value):
                self.assertIn(reason, w.turn()["error"])
        self.assertEqual(w.events[-1], "observed")
        self.assertEqual(w.clients["loco_servo"].calls, [])
        self.assertEqual(w.attempts, [])

    def test_out_hold_back_and_handback(self):
        w = self.world()
        w.motors[12].q = -.05
        def move_arms():
            if w.frames:
                for i in ARMS:
                    w.motors[i].q += .0001
        w.hook = move_arms
        result = w.terminal(w.turn(20, duration_s=.5), "completed")
        self.assertTrue(result["transition_completed"])
        self.assertNotIn("reached", result)
        self.assertEqual(result["measured_yaw_deg"], 20.)
        self.assertEqual(w.clients["loco_servo"].calls, ["pause"])
        self.assertEqual(w.events[:3], [("observe", "rt/arm_sdk"), "observed", ("publisher", "rt/arm_sdk")])
        self.assertEqual(w.gains, {12: (200, 5), **{i: (40, 1.5) if i in (19, 26) else (80, 3) for i in ARMS}})
        f = w.frames
        self.assertAlmostEqual(f[0].t, 10.5)
        self.assertTrue(all(a.yaw == -.05 and a.weight == (i/200)**2 for i, a in enumerate(f[:201])))
        self.assertTrue(all(abs(b.t-a.t-.01) < 1e-8 for a, b in zip(f, f[1:])))
        span = (math.radians(20)+.05) * math.pi / 1.2
        self.assertEqual(result["transition_s"], round(span, 3))
        steps = math.ceil(span*100)
        self.assertEqual(len(f), 201 + steps*2 + 100 + 30 + 200 + 5)
        self.assertTrue(all(a.yaw == math.radians(20) for a in f[200+steps:301+steps]))
        self.assertTrue(all(a.yaw == -.05 for a in f[-235:]))
        for i, frame in enumerate(f[-205:-5], 1):
            self.assertAlmostEqual(frame.weight, 1-i/200)
        self.assert_profile(f)
        self.assert_release(w)

    def test_subscriber_missing_late_and_stale(self):
        for scenario in ("missing", "late", "stale"):
            w = self.world()
            w.matches = False
            def change():
                if len(w.attempts) == 2:
                    if scenario == "late":
                        w.matches = True
                    if scenario == "stale":
                        w.fsm_age = .101
            w.hook = change
            result = w.terminal(w.turn(), "completed" if scenario == "late" else "error")
            self.assertEqual(w.attempts[0][2], 0)
            if scenario == "late":
                self.assertEqual(w.frames[0].weight, 0)
                self.assertAlmostEqual(w.frames[0].t, 10.7)
                self.assert_release(w)
            else:
                self.assertIn("订阅者" if scenario == "missing" else "过期", result["message"])
                self.assertEqual(w.frames, [])
                self.assertTrue(all(a[2] == 0 and a[3] > 0 for a in w.attempts))
                self.assertAlmostEqual(w.now, 11.5 if scenario == "missing" else 10.7)

    def test_stop_during_preparation_and_before_first_frame(self):
        for callback in ("before_read", "before_open"):
            w = self.world()
            setattr(w, callback, lambda: w.call("stop_move"))
            w.terminal(w.turn(), "cancelled")
            self.assertEqual(w.attempts, [])
            self.assertAlmostEqual(w.now, 10.01 if callback == "before_read" else 10.5)

    def test_local_arm_observer_is_not_a_robot_subscriber(self):
        w = self.world()
        w.stream._arm_observer = object()
        result = w.terminal(w.turn(), "error")
        self.assertIn("订阅者", result["message"])
        self.assertAlmostEqual(w.now, 11.5)
        self.assertEqual(w.attempts, [])
        w.writer._Writer__publication_matched_count = 2
        w.terminal(w.turn(), "completed")
        self.assert_release(w)

        # prepare 每次循环实时查询监听者，check_owners 之后才打开也要拦截。
        w = self.world()
        w.before_open = lambda: setattr(w.stream, "_arm_observer", object())
        result = w.terminal(w.turn(), "error")
        self.assertIn("订阅者", result["message"])
        self.assertEqual(w.attempts, [])

    def test_stale_during_admission_and_stop_during_discovery(self):
        w = self.world()
        w.before_read = lambda: setattr(w, "low_age", .100001)
        self.assertIn("LowState", w.turn()["error"])
        self.assertEqual(w.events[-1], "observed")
        self.assertEqual(w.clients["loco_servo"].calls, [])
        self.assertEqual(w.attempts, [])
        w.before_read = None
        w.low_age = .1
        w.matches = False
        w.hook = lambda: w.call("stop_move") if w.attempts else None
        w.terminal(w.turn(), "cancelled")
        self.assertEqual(len(w.attempts), 1)
        self.assertEqual(w.frames, [])

    def test_stop_during_takeover_and_zero_distance(self):
        w = self.world()
        w.pause_at(lambda f: f.weight == .25)
        reply = w.turn(duration_s=10)
        w.wait()
        w.call("stop_move")
        w.resume()
        result = w.terminal(reply, "cancelled")
        self.assertFalse(result["transition_completed"])
        self.assertTrue(all(f.yaw == 0 for f in w.frames))
        self.assertAlmostEqual(w.frames[-1].t - w.frames[100].t, .55)
        self.assert_release(w)
        w = self.world()
        w.motors[12].q = math.radians(10)
        result = w.terminal(w.turn(duration_s=10, hold_s=0), "completed")
        self.assertEqual(result["transition_s"], 0)
        self.assertAlmostEqual(w.frames[-1].t-w.frames[0].t, 4.05)
        self.assert_release(w)

    def test_ticks_resync_only_after_a_full_period(self):
        w = self.world()
        def jitter():
            if len(w.frames) == 25:
                w.now += .003
            if len(w.frames) == 75:
                w.now += .025
        w.hook = jitter
        w.terminal(w.turn(), "completed")
        dt = [round(b.t-a.t, 5) for a, b in zip(w.frames, w.frames[1:])]
        self.assertEqual(dt[24:27], [.013, .007, .01])
        self.assertEqual(dt[74:77], [.035, .01, .01])
        self.assertAlmostEqual(w.frames[-1].t-w.frames[0].t, len(dt)*.01+.025)
        self.assert_release(w)

    def test_keep_relative_center_and_limits(self):
        w = self.world()
        result = w.held(145)
        self.assertTrue(result["held"])
        self.assertEqual(result["measured_yaw_deg"], 145)
        status = w.call("status")
        self.assertEqual((status["state"], status["busy"], status["held"]), ("held", True, True))
        self.assertTrue(all(f.yaw == math.radians(145) for f in w.frames[-32:]))
        self.assertIn("累计", w.turn(.1)["error"])
        start = len(w.frames)
        w.resume(lambda f: len(w.frames) > start+100)
        self.assertTrue(all(f.yaw == math.radians(145) for f in w.frames[start:]))
        for target in (0, -145):
            first = len(w.frames) - 1
            reply = w.turn(-145, duration_s=.5)
            self.assertTrue(reply["accepted"])
            self.assertIn("上一条", w.turn(-1)["error"])
            w.resume(lambda f: w.card.state["state"] == "held")
            more = w.terminal(reply, "completed")
            self.assertEqual(more["target_yaw_deg"], target)
            self.assertEqual(more["measured_yaw_deg"], target)
            span = math.radians(145)*math.pi/1.2
            self.assertEqual(more["transition_s"], round(span, 3))
            self.assertAlmostEqual(w.frames[-32].t-w.frames[first].t, math.ceil(span*100)/100)
            self.assert_profile(w.frames[first:])
            self.assertAlmostEqual(w.frames[-1].yaw, math.radians(target))
        self.assertIn("累计", w.turn(-1)["error"])
        center = w.call("center")
        w.resume()
        result = w.terminal(center, "completed")
        self.assertEqual(result["action"], "center")
        self.assertTrue(result["centered"])
        self.assertEqual(result["measured_yaw_deg"], -145)
        self.assertAlmostEqual(w.frames[-1].yaw, 0.)
        self.assert_profile(w.frames)
        self.assert_release(w)
        self.assertTrue(w.notices.empty())

    def test_full_290_degree_profile(self):
        w = self.world()
        w.motors[12].q = math.radians(145)
        result = w.held(-145)
        span = math.radians(290)*math.pi/1.2
        self.assertEqual(result["transition_s"], round(span, 3))
        outward = w.frames[200:-31]
        self.assertAlmostEqual(outward[-1].t-outward[0].t, math.ceil(span*100)/100)
        self.assertAlmostEqual(outward[0].yaw, math.radians(145))
        self.assertAlmostEqual(outward[-1].yaw, -math.radians(145))
        self.assert_profile(outward)
        worker = w.card.job.worker
        w.call("stop_move")
        w.resume()
        worker.join(2)
        self.assert_release(w)

    def test_center_during_relative_and_notifications_do_not_block_frames(self):
        w = self.world()
        w.notify_gate = threading.Event()
        w.pause_at(lambda f: w.card.state["state"] == "held" and len(w.frames) > 450)
        reply = w.turn(20, keep=True)
        w.wait()
        self.assertTrue(w.notices.empty())
        w.notify_gate.set()
        w.terminal(reply, "completed")
        relative = w.turn(50)
        w.resume(lambda f: f.yaw > math.radians(25))
        angle = w.frames[-1].yaw
        center = w.call("center")
        w.resume()
        events = [w.notices.get(timeout=2), w.notices.get(timeout=2)]
        self.assertEqual({e[0]: e[1] for e in events},
                         {relative["action_id"]: "cancelled", center["action_id"]: "completed"})
        self.assertAlmostEqual(max(f.yaw for f in w.frames), angle)
        self.assertAlmostEqual(w.frames[-1].yaw, 0)
        self.assert_release(w)
        self.assertTrue(w.notices.empty())

    def test_stop_out_hold_and_slow_return(self):
        for phase in ("turning", "holding", "returning"):
            w = self.world()
            w.pause_at(lambda f: w.card.state["state"] == phase and f.yaw > .1)
            reply = w.turn(35, duration_s=10)
            w.wait()
            self.assertIn("上一条", w.turn()["error"])
            now, yaw = w.now, w.frames[-1].yaw
            w.call("stop_move")
            w.resume()
            result = w.terminal(reply, "cancelled")
            self.assertEqual(result["transition_completed"], phase != "turning")
            self.assertLessEqual(w.frames[-1].t-now, yaw*math.pi/1.2 + 2.37)
            self.assertAlmostEqual(w.frames[-1].yaw, 0.)
            self.assert_release(w)

    def test_fault_during_every_phase(self):
        for phase in ("taking_over", "turning", "holding", "held", "relative", "returning", "settle", "releasing"):
            with self.subTest(phase=phase):
                w = self.world()
                if phase in ("held", "relative"):
                    w.held()
                    reply = w.turn(30)
                    if phase == "relative":
                        w.resume(lambda f: f.yaw > math.radians(15))
                else:
                    def match(f):
                        state = w.card.state["state"]
                        if phase == "settle":
                            return state == "returning" and f.yaw == 0
                        return phase == state and (phase != "turning" or f.yaw > .03)
                    w.pause_at(match)
                    reply = w.turn(25)
                    w.wait()
                mark = len(w.frames)
                w.fsm_age = .101
                w.resume()
                result = w.terminal(reply, "error")
                self.assertIn("FSM", result["message"])
                self.assertEqual(result["state"], "failed")
                self.assertTrue(all(f.yaw == w.frames[mark-1].yaw for f in w.frames[mark:]))
                self.assertTrue(all(b.weight <= a.weight for a,b in zip(w.frames[mark-1:], w.frames[mark:])))
                self.assert_release(w)
                self.assertTrue(w.notices.empty())

    def test_stale_joint_measurement_and_pending_completions(self):
        for stopping in (True, False):
            w = self.world()
            w.held()
            relative = w.turn(5)
            center = w.call("center") if stopping else None
            w.low_age = .101
            w.resume()
            ids = {relative["action_id"]}
            if center:
                ids.add(center["action_id"])
            for _ in range(len(ids)):
                ident, status, result, _, _ = w.notices.get(timeout=2)
                ids.remove(ident)
                self.assertEqual(status, "error")
                self.assertIn("过期", result["message"])
                self.assertIsNone(result["measured_yaw_deg"])
                self.assertIn("未能读到", result["measurement_note"])
                if stopping:
                    self.assertIn("停止时", result["measurement_note"])
            self.assertTrue(w.notices.empty())
            self.assert_release(w)

    def test_blind_release_and_emergency_modes(self):
        for kind in ("tilt", "stale", "nonfinite", "write", 801, 0, 1, 2, 3, 4):
            with self.subTest(kind=kind):
                w = self.world()
                w.pause_at(lambda f: f.yaw == math.radians(120))
                reply = w.turn(120)
                w.wait()
                start = len(w.frames)
                if kind == "tilt":
                    w.imu.rpy[0] = math.radians(25.1)
                elif kind == "stale":
                    w.low_age = .101
                elif kind == "nonfinite":
                    w.motors[15].dq = math.nan
                elif kind == "write":
                    w.fail = lambda y, weight: weight == 1
                else:
                    w.fsm_id = kind
                w.resume()
                result = w.terminal(reply, "error")
                self.assertIn("请", result["message"])
                tail = w.frames[start:]
                self.assertTrue(all(f.yaw == math.radians(120) for f in tail))
                if kind in range(5):
                    self.assertTrue(all(f.weight == 0 for f in tail))
                    self.assertLessEqual(tail[0].t-w.frames[start-1].t, .021)
                else:
                    self.assertAlmostEqual(tail[-6].t-tail[0].t, 8, delta=.011)
                    self.assertAlmostEqual(tail[399].weight, .5, delta=.002)
                self.assert_release(w)

    def test_obstruction_relaxes_only_once(self):
        for blocked_twice in (False, True):
            w = self.world()
            w.pause_at(lambda f: f.yaw > math.radians(35))
            reply = w.turn(60)
            w.wait()
            mark = len(w.frames)
            w.motors[12].q = w.frames[-1].yaw - math.radians(11)
            if blocked_twice:
                w.resume(lambda f: f.yaw < math.radians(30))
                w.motors[12].q = w.frames[-1].yaw + math.radians(21)
            angle = w.frames[-1].yaw if blocked_twice else 0
            w.resume()
            result = w.terminal(reply, "error")
            self.assertIn("受阻", result["message"])
            self.assertLess(w.frames[mark].yaw, w.frames[mark-1].yaw)
            self.assertAlmostEqual(w.frames[-1].yaw, angle)
            self.assert_release(w)

    def test_failed_zero_has_recovery_and_log(self):
        for fault in (False, True):
            w = self.world()
            w.pause_at(lambda f: f.weight == 1)
            reply = w.turn()
            w.wait()
            w.fail = lambda y, weight: weight == 0
            if fault:
                w.low_age = .2
            with patch("builtins.print") as log:
                w.resume()
                result = w.terminal(reply, "error", busy=True)
            self.assertIn("腰和双臂可能仍由 arm_sdk 控制", result["message"])
            self.assertIn("遥控器", str(log.call_args))
            self.assertIn("过期" if fault else "写入失败", result["message"])
            self.assertTrue(all(a[2] == 0 for a in w.attempts[-5:]))
            self.assertIn("error", w.call("move", "loco"))

    def test_unconfirmed_zero_reports_recovery_to_turn_and_peers(self):
        w = self.world()
        w.fail = lambda yaw, weight: bool(w.frames) and weight == 0
        with patch("builtins.print"):
            result = w.terminal(w.turn(), "error", busy=True)
        message = result["message"]
        self.assertIn("写入失败", message)
        self.assertIn("先扶稳或吊住机器人，再用遥控器切到阻尼", message)
        attempts = len(w.attempts)
        self.assertEqual(w.turn()["error"], message)
        self.assertEqual(w.call("move", "loco")["error"], message)
        self.assertEqual(len(w.attempts), attempts)

    def test_emergency_during_blind_release_overrides_stale_joints(self):
        w = self.world()
        w.pause_at(lambda f: f.yaw > 1)
        reply = w.turn(145)
        w.wait()
        w.low_age = .11
        w.resume(lambda f: f.weight < .9)
        index = len(w.frames)
        w.fsm_id = 1
        w.resume()
        result = w.terminal(reply, "error")
        self.assertIn("过期", result["message"])
        self.assertEqual(w.frames[index].weight, 0)
        self.assertAlmostEqual(w.frames[index].t-w.frames[index-1].t, .01)
        self.assert_release(w)

    def test_held_fault_without_pending_id_never_reports_twice(self):
        w = self.world()
        w.held()
        worker = w.card.job.worker
        w.fsm_id = 1
        w.resume()
        worker.join(2)
        self.assertEqual(w.call("status")["state"], "failed")
        self.assertTrue(w.notices.empty())
        self.assert_release(w)

    def test_shutdown_does_not_warn_if_zero_was_acknowledged(self):
        w = self.world()
        w.pause_at(lambda f: f.weight == 0 and len(w.frames) > 1)
        reply = w.turn()
        w.wait()
        w.fail = lambda y, weight: True
        with patch("builtins.print") as log:
            w.shutdown()
            result = w.terminal(reply, "error", retries=0)
        self.assertNotIn("可能仍由", str(log.call_args))
        self.assertNotIn("可能仍由", result["message"])
        self.assertEqual(w.frames[-1].weight, 0.)

    def test_teleop_claim_already_opening_excludes_turn(self):
        w = self.world()
        opened, done = threading.Event(), threading.Event()
        def open_channel():
            opened.set()
            done.wait(2)
        w.stream._prepared = True
        w.stream.cfg["live_enabled"] = True
        w.stream.profile = {}
        w.stream._fresh = lambda: ({}, list(POSE), [0.]*10)
        w.stream._channel = NS(open=open_channel, close=lambda: None)
        thread = threading.Thread(target=w.stream.dispatch, args=("claim", {}))
        thread.start()
        try:
            self.assertTrue(opened.wait(1))
            self.assertIn("遥操", w.turn()["error"])
            self.assertEqual(w.attempts, [])
        finally:
            done.set()
            thread.join(1)
        self.assertTrue(w.stream.status()["ownership_held"])
        self.assertIn("遥操", w.turn()["error"])

    def test_shutdown_held_extremes_and_deadline_during_fault(self):
        for angle, fault in [(145, False), (-145, False), (145, True)]:
            with self.subTest(angle=angle, fault=fault):
                w = self.world()
                w.held(angle)
                start = w.now
                w.mode = 1
                if fault:
                    def delay():
                        if w.card.state["state"] == "returning":
                            w.now += 6
                            w.low_age = .2
                            w.hook = None
                    w.hook = delay
                with patch("builtins.print") as log:
                    w.shutdown()
                self.assertNotIn("可能仍由", str(log.call_args))
                self.assert_release(w)
                self.assertLessEqual(w.now-start, 12.000001)
                self.assertEqual(w.events[-1], "low_stop")
                self.assertEqual(w.events[-2][0], "closed")
                if fault:
                    self.assertAlmostEqual(w.now-start, 12, delta=.02)
                    self.assertEqual(w.call("status")["state"], "failed")
                else:
                    self.assertAlmostEqual(w.frames[-1].yaw, 0.)
                    self.assertAlmostEqual(w.now-start, 8.98, delta=.02)
                self.assertTrue(w.notices.empty())

    def test_shutdown_unconfirmed_handback_for_turn_and_center(self):
        for center in (False, True):
            w = self.world()
            if center:
                w.held()
                reply = w.call("center")
            else:
                w.pause_at(lambda f: f.yaw > .05)
                reply = w.turn()
                w.wait()
            w.fail = lambda y, weight: weight == 0
            with patch("builtins.print") as log:
                w.shutdown()
                result = w.terminal(reply, "error", busy=True, retries=0)
            self.assertIn("腰和双臂可能仍由 arm_sdk 控制", result["message"])
            self.assertIn("遥控器", str(log.call_args))
            self.assertTrue(all(a[2] == 0 for a in w.attempts[-5:]))
            self.assertTrue(w.notices.empty())

    def test_mode_wait_is_bounded_and_does_not_fail(self):
        w = self.world()
        w.hook = lambda: setattr(w, "mode", 1) if w.frames else None
        w.terminal(w.turn(), "completed")
        self.assert_release(w)
        self.assertAlmostEqual(w.now-w.frames[-1].t, 2, delta=.011)

    def test_cross_stops_and_waist_lifecycle_during_relative_move(self):
        w = self.world()
        w.point.active = {"motion": "point"}
        for action in ("status", "info", "start", "stop", "center", "start"):
            self.assertNotIn("error", w.call(action))
            self.assertTrue(w.point.busy)
        self.assertIn("loco_relative_move", w.turn()["error"])
        self.assertFalse(w.frames)
        w.call("stop_move")
        self.assertEqual(w.clients["loco"].calls, ["stop_move"])
        self.assertIn("point_stop", w.events)
        self.assertFalse(w.point.busy)
        for name, action in (("loco", "stop_move"), ("loco_relative_move", "stop_move"),
                             ("smart_motion", "interrupt_motion"), ("waist", "stop")):
            with self.subTest(name=name):
                w = self.world()
                w.pause_at(lambda f: f.yaw > .05)
                reply = w.turn(25)
                w.wait()
                w.call(action, name)
                w.resume()
                w.terminal(reply, "cancelled")
                self.assertEqual(w.frames[-1].yaw, 0.)
                self.assert_release(w)
                if name == "waist":
                    self.assertEqual(w.clients["loco"].calls, [])
                    self.assertIn("停用", w.turn()["error"])

    def test_all_peer_schema_actions_and_default_deny(self):
        w = self.world()
        w.held()
        loco = load_class("device.py", "LocoPlugin")
        arm = load_class("device.py", "ArmActionPlugin", _ARM_ACTION_MAP={})
        fake_arm = NS(_stream=NS(public_motion_topics=False, motion_control=NS(control_interface=lambda mode: {})))
        fake_servo = NS(_descriptor=NS(dof=10, resources=[]), _expected_hz=100,
                        _grippers_enabled=False, _state_topic="/state")
        tools = [
            loco._loco_tool(None), loco._switch_mode_tool(None), loco._switch_mode_expert_tool(None),
            arm.get_tool(fake_arm), *w.point.get_tools(),
            load_class("device.py", "SpatialPlugin")._spatial_tool(None),
            load_class("controlled_spatial.py", "ControlledSpatialPlugin")._tool_def(None),
            G1LocoServoPlugin.get_tool(None),
            load_class("servo.py", "G1ServoPlugin").get_tool(fake_servo),
            load_class("servo_eef.py", "G1ServoEefPlugin").get_tool(fake_servo),
        ]
        nav = {"start_mapping", "tag_place", "untag_place", "navigate_to_tag", "navigate_to_pose", "resume_nav"}
        streams = {"start", "resume"}
        blocked = {
            "loco": {"move", "set_stand_height", "wave_hand", "shake_hand"},
            "switch_mode": {"lie2standup", "standup2lie", "standup2squat", "squat2standup"},
            "switch_mode_expert": {"switch_mode_expert"},
            "arm": {"execute", "release", "finish"}, "loco_relative_move": {"move"},
            "controlled_spatial": nav | {"load_map", "delete_map"}, "spatial": nav,
            "servo": streams, "servo_eef": streams, "loco_servo": streams,
        }
        self.assertEqual({t["name"] for t in tools}, set(blocked))
        self.assertEqual(set(waist.ALLOWED), set(blocked))
        for definition in tools:
            name = definition["name"]
            props = definition["inputSchema"]["properties"]
            enum = props.get("action", props.get("mode"))
            verbs = set(enum["enum"]) if enum else {name}
            self.assertTrue(blocked[name] <= verbs, name)
            self.assertEqual(waist.ALLOWED[name] - {"start", "stop", "info", "pause"} - verbs, set(), name)
            # Cross-card stops end this hold. Exercise those at the end.
            for action in (verbs | {"start", "stop", "info", "new_action"}) - {"stop_move"}:
                with self.subTest(name=name, action=action):
                    result = w.call(action, name)
                    if name == "switch_mode" and action in verbs:
                        self.assertEqual(w.bundle.dispatch(name, {"mode": action}), result)
                    if action in blocked[name] or action == "new_action":
                        self.assertIn("保持中", result["error"])
                    else:
                        self.assertEqual(result["ret"], 0)
        self.assertIn("保持中", w.bundle.dispatch("switch_mode_expert", {"fsm_id": 801})["error"])
        self.assertEqual(w.call("switch_mode", "switch_mode", mode="emergency_stop")["ret"], 0)
        self.assertIn("保持中", w.call("switch_mode", "switch_mode", mode="lie2standup")["error"])
        self.assertIn("保持中", w.call("config", "loco_servo")["error"])
        self.assertEqual(w.stream.dispatch("claim", {})["error"], "legacy_motion_pending")
        job = w.card.job
        for name in ("loco", "loco_relative_move"):
            self.assertEqual(w.call("stop_move", name)["ret"], 0)
        w.resume()
        job.worker.join(2)
        self.assert_release(w)

    def test_peers_counted_until_last_dispatch_and_exception(self):
        w = self.world()
        entered = queue.Queue()
        def wait_peer():
            done = threading.Event()
            entered.put(done)
            done.wait(2)
        arm = w.clients["arm"]
        arm.on_call = wait_peer
        tasks = []
        for _ in range(2):
            thread = threading.Thread(target=w.call, args=("execute", "arm"))
            thread.start()
            tasks.append((thread, entered.get(timeout=1)))
        for thread, done in tasks:
            self.assertIn("arm", w.turn()["error"])
            done.set()
            thread.join(1)
        arm.on_call = lambda: 1/0
        with self.assertRaises(ZeroDivisionError):
            w.call("release", "arm")
        self.assertFalse(w.frames)
        self.assertFalse(w.clients["loco_servo"].calls)
        w.terminal(w.turn(), "completed")
        self.assert_release(w)

    def test_turn_reserves_before_rpc_and_keeps_ownership_through_fade(self):
        w = self.world()
        entered, done = threading.Event(), threading.Event()
        def rpc():
            entered.set()
            done.wait(2)
            return {"available": True}
        w.card.base_available = rpc
        w.pause_at(lambda f: w.card.state["state"] == "releasing" and f.weight < .2)
        results = []
        thread = threading.Thread(target=lambda: results.append(w.turn()))
        thread.start()
        self.assertTrue(entered.wait(1))
        for name, action in (("loco", "move"), ("arm", "release"), ("servo", "start"),
                             ("loco_relative_move", "move")):
            self.assertIn("正在转动", w.call(action, name)["error"])
        self.assertIn("上一条", w.turn()["error"])
        self.assertEqual(w.stream.dispatch("claim", {})["error"], "legacy_motion_pending")
        self.assertEqual(w.call("emergency_stop", "switch_mode")["ret"], 0)
        self.assertEqual(w.frames, [])
        done.set()
        thread.join(1)
        w.wait()
        self.assertIn("正在转动", w.call("execute", "arm")["error"])
        w.resume()
        w.terminal(results[0], "completed")
        self.assert_release(w)
        self.assertEqual(w.call("execute", "arm")["ret"], 0)
        self.assertNotEqual(w.stream.dispatch("claim", {}).get("error"), "legacy_motion_pending")

    def test_turn_open_failure_waits_for_mcp_reply_including_write_error(self):
        for write_error in (None, BrokenPipeError("client disconnected")):
            with self.subTest(write_error=type(write_error).__name__ if write_error else None):
                w = self.world()
                open_failed = threading.Event()
                worker_ref = []
                def fail_open():
                    worker_ref.append(threading.current_thread())
                    open_failed.set()
                    raise RuntimeError("dds open failed")
                w.before_open = fail_open
                dispatched = []
                orig_dispatch = w.bundle.dispatch
                def spy_dispatch(name, args):
                    res = orig_dispatch(name, args)
                    dispatched.append(res)
                    return res
                with patch.object(w.bundle, "dispatch", side_effect=spy_dispatch), \
                        patch.object(waist, "report", wraps=waist.report) as report_spy:
                    def before_write():
                        self.assertTrue(open_failed.wait(2))
                        worker_ref[0].join(2)
                        self.assertFalse(worker_ref[0].is_alive())
                        self.assertEqual(w.card.state["state"], "failed")
                        self.assertEqual(report_spy.call_count, 0)
                        self.assertTrue(w.notices.empty())
                    def before_body():
                        self.assertEqual(report_spy.call_count, 0)
                        self.assertTrue(w.notices.empty())
                    args = {"action": "turn", "yaw_deg": 10, "confirm": True}
                    if write_error is None:
                        reply = post_mcp(w.bundle, "waist", args,
                                         before_write=before_write, before_body=before_body)
                        self.assertEqual(reply, dispatched[0])
                    else:
                        with self.assertRaises(BrokenPipeError):
                            post_mcp(w.bundle, "waist", args,
                                     before_write=before_write, write_error=write_error)
                        reply = dispatched[0]
                    result = w.terminal(reply, "error")
                    self.assertIn("dds open failed", result["message"])
                    self.assertEqual(report_spy.call_count, 1)
                    self.assertTrue(w.notices.empty())
                    self.assertEqual(w.card.awaiting_reply, {})

    def test_relative_turn_and_center_wait_for_mcp_reply(self):
        # 1) 保持中的相对 turn：终态早于回复写出时暂存，100 Hz 线程不阻塞，写出后恰好发一次。
        w = self.world()
        w.held(10)
        with patch.object(waist, "report", wraps=waist.report) as report_spy:
            def before_write():
                # 放开工作线程完成相对转动并继续进入保持帧，证明 100 Hz 线程未因等待回复阻塞。
                w.resume(lambda f: w.card.state["state"] == "held")
                self.assertEqual(w.card.state["target_yaw_deg"], 25.)
                self.assertEqual(report_spy.call_count, 0)
                self.assertTrue(w.notices.empty())
            def before_body():
                self.assertEqual(report_spy.call_count, 0)
                self.assertTrue(w.notices.empty())
            reply = post_mcp(w.bundle, "waist",
                             {"action": "turn", "yaw_deg": 15, "duration_s": .5, "confirm": True},
                             before_write=before_write, before_body=before_body)
            result = w.terminal(reply, "completed")
            self.assertEqual(result["target_yaw_deg"], 25.)
            self.assertIs(w.call("status")["busy"], True)
            self.assertEqual(report_spy.call_count, 1)
            self.assertTrue(w.notices.empty())
            self.assertEqual(w.card.awaiting_reply, {})

        # 2) center：回复写出前已完成回正并退出工作线程，写出前不发终态，写出后恰好发一次。
        worker = w.card.job.worker
        with patch.object(waist, "report", wraps=waist.report) as report_spy:
            def before_write():
                w.resume()
                worker.join(2)
                self.assertFalse(worker.is_alive())
                self.assertEqual(w.card.state["action"], "center")
                self.assertEqual(w.card.state["state"], "completed")
                self.assertEqual(report_spy.call_count, 0)
                self.assertTrue(w.notices.empty())
            def before_body():
                self.assertEqual(report_spy.call_count, 0)
                self.assertTrue(w.notices.empty())
            center = post_mcp(w.bundle, "waist", {"action": "center"},
                              before_write=before_write, before_body=before_body)
            result = w.terminal(center, "completed")
            self.assertEqual(result["action"], "center")
            self.assertTrue(result["centered"])
            self.assertEqual(report_spy.call_count, 1)
            self.assertTrue(w.notices.empty())
            self.assertEqual(w.card.awaiting_reply, {})
            self.assert_release(w)

        # 3) 相对转动途中 center：已写出回复的相对 turn 立即报 cancelled，未写出回复的 center 暂存到写出后。
        w = self.world()
        w.held(20)
        relative = post_mcp(w.bundle, "waist",
                            {"action": "turn", "yaw_deg": 40, "duration_s": 1.0, "confirm": True})
        w.resume(lambda f: f.yaw > math.radians(30))
        worker = w.card.job.worker
        with patch.object(waist, "report", wraps=waist.report) as report_spy:
            def before_write():
                w.resume()
                worker.join(2)
                self.assertFalse(worker.is_alive())
                w.terminal(relative, "cancelled")
                self.assertEqual(report_spy.call_count, 1)
                self.assertTrue(w.notices.empty())
            center = post_mcp(w.bundle, "waist", {"action": "center"},
                              before_write=before_write)
            result = w.terminal(center, "completed")
            self.assertEqual(result["action"], "center")
            self.assertTrue(result["centered"])
            self.assertEqual(report_spy.call_count, 2)
            self.assertTrue(w.notices.empty())
            self.assertEqual(w.card.awaiting_reply, {})
            self.assert_release(w)

    def test_acp_busy_matches_weight_ownership(self):
        # 正常完成：终态与实时 status 的 busy 均为 False。
        w = self.world()
        done = w.terminal(w.turn(10, duration_s=.5), "completed", busy=False)
        self.assertIs(done["busy"], False)
        self.assertIs(w.call("status")["busy"], False)

        # keep 到位及相对 turn 到位：终态快照 busy 为 False，实时 status 仍为 True。
        w = self.world()
        held = w.held(10)
        self.assertIs(held["busy"], False)
        self.assertIs(w.call("status")["busy"], True)
        rel = w.turn(5, duration_s=.5)
        w.resume(lambda f: w.card.state["state"] == "held")
        rel_done = w.terminal(rel, "completed", busy=False)
        self.assertIs(rel_done["busy"], False)
        self.assertIs(w.call("status")["busy"], True)
        center = w.call("center")
        w.resume()
        centered = w.terminal(center, "completed", busy=False)
        self.assertIs(centered["busy"], False)
        self.assertIs(w.call("status")["busy"], False)

        # 所有零权重写入都失败：turn 和 center 的终态 busy 均为 True。
        for use_center in (False, True):
            with self.subTest(use_center=use_center):
                w = self.world()
                if use_center:
                    w.held(10)
                    reply = w.call("center")
                else:
                    w.pause_at(lambda f: f.weight == 1)
                    reply = w.turn(10, duration_s=.5)
                    w.wait()
                w.fail = lambda yaw, weight: weight == 0
                with patch("builtins.print"):
                    w.resume()
                    failed = w.terminal(reply, "error", busy=True)
                self.assertIs(failed["busy"], True)
                self.assertIs(w.call("status")["busy"], True)

    def test_other_card_action_id_and_non_action_results_do_nothing(self):
        w = self.world()
        open_failed = threading.Event()
        worker_ref = []
        def fail_open():
            worker_ref.append(threading.current_thread())
            open_failed.set()
            raise RuntimeError("dds open failed")
        w.before_open = fail_open

        with patch.object(waist, "report", wraps=waist.report) as report_spy:
            pending = w.bundle.dispatch("waist", {"action": "turn", "yaw_deg": 10, "confirm": True})
            self.assertTrue(open_failed.wait(2))
            worker_ref[0].join(2)
            self.assertEqual(report_spy.call_count, 0)
            self.assertTrue(w.notices.empty())

            for payload in (
                {"ret": 0, "action_id": "g1_point_other123"},
                {"ret": 0},
                {"ret": 0, "action_id": None},
                {"ret": 0, "action_id": ""},
                {"ret": 0, "action_id": ["unhashable"]},
                ["not-a-dict"],
            ):
                with self.subTest(payload=payload), \
                        patch.object(w.clients["loco"], "dispatch", return_value=payload):
                    reply = post_mcp(w.bundle, "loco", {"action": "get_fsm_id"})
                    self.assertEqual(reply, payload)
                self.assertEqual(report_spy.call_count, 0)
                self.assertTrue(w.notices.empty())

            for ignored in ("g1_point_other123", None, "", 123, ["unhashable"]):
                w.card.response_sent(ignored)
            self.assertEqual(report_spy.call_count, 0)
            self.assertTrue(w.notices.empty())

            w.card.response_sent(pending["action_id"])
            w.terminal(pending, "error")
            self.assertEqual(report_spy.call_count, 1)
            w.card.response_sent(pending["action_id"])
            self.assertEqual(report_spy.call_count, 1)
            self.assertTrue(w.notices.empty())
            self.assertEqual(w.card.awaiting_reply, {})

        for no_waist_bundle in (
            NS(dispatch=lambda name, args: {"accepted": True, "action_id": "other_1"}),
            NS(_waist=None, dispatch=lambda name, args: {"accepted": True, "action_id": "other_2"}),
        ):
            reply = post_mcp(no_waist_bundle, "loco", {"action": "move"})
            self.assertTrue(reply["accepted"])
            self.assertIn("action_id", reply)

    def test_real_plugin_public_methods(self):
        servo_cls = load_class("servo.py", "G1ServoPlugin", methods=("occupies_arms",))
        servo_eef_cls = load_class("servo_eef.py", "G1ServoEefPlugin", methods=("occupies_arms",))
        arm_cls = load_class("device.py", "ArmActionPlugin",
                             methods=("occupies_arms", "observes_arm_sdk"))
        loco_cls = load_class("device.py", "LocoPlugin",
                              methods=("pause_streaming", "stop_base", "_stop_move", "dispatch"))

        for cls in (servo_cls, servo_eef_cls):
            with self.subTest(cls=cls.__name__):
                self.assertIs(cls.occupies_arms(NS(_running=False, _channel=NS(weight=0.0))), False)
                self.assertIs(cls.occupies_arms(NS(_running=True, _channel=NS(weight=0.0))), True)
                self.assertIs(cls.occupies_arms(NS(_running=False, _channel=NS(weight=0.1))), True)

        self.assertIs(arm_cls.occupies_arms(NS(_stream=None)), False)
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=None)), False)

        idle_stream = NS(status=lambda: {"ownership_held": False}, observes_arm_sdk=False)
        busy_stream = NS(status=lambda: {"ownership_held": True}, observes_arm_sdk=True)
        self.assertIs(arm_cls.occupies_arms(NS(_stream=idle_stream)), False)
        self.assertIs(arm_cls.occupies_arms(NS(_stream=busy_stream)), True)
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=idle_stream)), False)
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=busy_stream)), True)

        stream = arm_stream.ArmStreamExecutor({}, "g1", None)
        self.assertIs(stream.observes_arm_sdk, False)
        self.assertIs(arm_cls.occupies_arms(NS(_stream=stream)), False)
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=stream)), False)
        stream.session_id = "teleop"
        stream._arm_observer = object()
        self.assertIs(stream.observes_arm_sdk, True)
        self.assertIs(arm_cls.occupies_arms(NS(_stream=stream)), True)
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=stream)), True)
        stream._arm_observer = None
        self.assertIs(arm_cls.observes_arm_sdk(NS(_stream=stream)), False)

        paused = []
        loco_cls.pause_streaming(NS(_pause_loco_servo=lambda: paused.append(True)))
        self.assertEqual(paused, [True])

        stop_paused, stopped = [], []
        loco_obj = loco_cls.__new__(loco_cls)
        loco_obj._pause_loco_servo = lambda: stop_paused.append(True)
        loco_obj._smart_motion = None
        loco_obj._fallback_motion = None
        loco_obj._slam_client = None
        loco_obj._client = NS(StopMove=lambda: (stopped.append(True), 0)[1])
        stop_result = loco_obj.stop_base()
        self.assertIsNotNone(stop_result)
        self.assertEqual(stop_result, {"ret": 0, "state": "idle"})
        self.assertEqual(stop_paused, [True])
        self.assertEqual(stopped, [True])

    def test_waist_requires_confirmed_chassis_stream_handoff(self):
        loco_cls = load_class("device.py", "LocoPlugin", methods=("pause_streaming",))
        w = self.world()
        loco = loco_cls.__new__(loco_cls)
        w.card.loco = loco
        pauses = []

        def pause():
            pauses.append(True)
            return reply

        class Stream:
            pause_for_handoff = staticmethod(pause)

        loco._pause_loco_servo = lambda: pause_loco_servo(Stream())
        for reply in (None, {"state": "paused", "stop_fault": True},
                      {"state": "paused", "ok": False}, {"state": "running"}):
            with self.subTest(reply=reply):
                result = w.turn()
                self.assertIs(result.get("accepted"), False)
                self.assertIn("loco_servo", result["error"])
                self.assertFalse(w.card.busy)
                self.assertIsNone(w.card.job)
                self.assertFalse(w.attempts)
                self.assertFalse(w.frames)
        reply = {"state": "paused"}
        w.terminal(w.turn(), "completed")
        self.assertEqual(len(pauses), 5)
        self.assert_release(w)

    def test_missing_loco_stop_base_raises_on_stop_move(self):
        w = self.world()
        w.card.loco = NS()
        with self.assertRaises(AttributeError):
            w.call("stop_move")

    def test_missing_peer_interface_rejects_turn_without_pause_or_frames(self):
        cases = (
            ("arm_occupies_arms", lambda w: setattr(w.card, "arm", NS(observes_arm_sdk=lambda: False))),
            ("arm_observes_arm_sdk", lambda w: setattr(w.card, "arm", NS(occupies_arms=lambda: False))),
            ("servo_occupies_arms", lambda w: setattr(w.card, "servos", (NS(PREFIX="servo"),))),
            ("servo_prefix", lambda w: setattr(w.card, "servos", (NS(occupies_arms=lambda: False),))),
            ("loco_pause_streaming", lambda w: setattr(w.card, "loco", NS())),
            ("point_busy", lambda w: setattr(w.card, "point", NS(faulted=False))),
            ("point_faulted", lambda w: setattr(w.card, "point", NS(busy=False))),
        )
        for label, break_interface in cases:
            with self.subTest(case=label):
                w = self.world()
                break_interface(w)
                reply = w.turn()
                self.assertIs(reply.get("accepted"), False)
                self.assertIn("error", reply)
                self.assertEqual(w.clients["loco_servo"].calls, [])
                self.assertEqual(w.attempts, [])
                self.assertEqual(w.frames, [])
                self.assertIsNone(w.card.job)
                self.assertEqual(w.card.state, {"state": "idle", "busy": False})

    def test_unlisted_card_default_deny_and_teleop_exemption(self):
        w = self.world()
        extras = [
            Peer("extra_base", resource="base"),
            Peer("extra_arm", resource=["arm_l"]),
            Peer("extra_waist", resource=["waist", "x"]),
            Peer("extra_mouth", resource="mouth"),
            Peer("extra_no_resource", resource=None),
            Peer("extra_no_schema", include_schema=False),
            Peer("extra_sensor", resource="base", tool_type="sensor"),
        ]
        w.bundle._plugins.extend(extras)
        peers_during_teaching = []
        w.teaching.on_call = lambda: peers_during_teaching.append(dict(w.card.peers))
        w.held()
        try:
            for name in ("extra_base", "extra_arm", "extra_waist"):
                peer = next(p for p in extras if p.PREFIX == name)
                for action in ("start", "move", "execute", "resume", "custom_action"):
                    with self.subTest(name=name, action=action):
                        self.assertIn("保持中", w.call(action, name)["error"])
                self.assertEqual(peer.calls, [])
                for action in ("stop", "stop_move", "pause", "info", "status", "emergency_stop"):
                    with self.subTest(name=name, action=action):
                        self.assertEqual(w.call(action, name)["ret"], 0)
            for name in ("extra_mouth", "extra_no_resource", "extra_no_schema", "extra_sensor"):
                for action in ("start", "move", "custom_action", "info", "stop"):
                    with self.subTest(name=name, action=action):
                        self.assertEqual(w.call(action, name)["ret"], 0)
            self.assertEqual(w.teleop.get_tool()["inputSchema"]["x-resource"], ["arm_l", "arm_r"])
            for action in ("info", "record_start"):
                with self.subTest(name="teleop_control", action=action):
                    self.assertEqual(w.call(action, "teleop_control")["ret"], 0)
            self.assertEqual(w.teaching.get_tool()["inputSchema"]["x-resource"], ["arm_l", "arm_r"])
            for action in ("start", "ui", "preview"):
                with self.subTest(name="g1_teaching", action=action):
                    self.assertEqual(w.call(action, "g1_teaching")["ret"], 0)
            self.assertEqual(peers_during_teaching, [{}, {}, {}])
            self.assertEqual(dict(w.card.peers), {})
            self.assertEqual(w.stream.dispatch("claim", {})["error"], "legacy_motion_pending")
        finally:
            job = w.card.job
            w.call("stop_move")
            w.resume()
            if job and job.worker:
                job.worker.join(2)
        self.assert_release(w)
        peers_during_teaching.clear()
        for action in ("start", "ui", "preview"):
            with self.subTest(name="g1_teaching_idle", action=action):
                self.assertEqual(w.call(action, "g1_teaching")["ret"], 0)
        self.assertEqual(peers_during_teaching, [{}, {}, {}])
        self.assertEqual(dict(w.card.peers), {})

    def test_emergency_stop_via_switch_mode_allowed_across_loco_tools(self):
        w = self.world()
        w.held()
        try:
            for tool_name in ("loco", "switch_mode", "switch_mode_expert"):
                with self.subTest(tool=tool_name):
                    self.assertEqual(
                        w.call("switch_mode", tool_name, mode="emergency_stop")["ret"], 0
                    )
                    self.assertIn(
                        "保持中",
                        w.call("switch_mode", tool_name, mode="lie2standup")["error"],
                    )
        finally:
            job = w.card.job
            w.call("stop_move")
            w.resume()
            if job and job.worker:
                job.worker.join(2)
        self.assert_release(w)

    def test_switch_mode_expert_emergency_fsm_allowed_and_others_denied(self):
        w = self.world()
        w.held()
        expert = w.clients["switch_mode_expert"]
        try:
            for fsm_id in (0, 1, "0", "1"):
                with self.subTest(phase="held", allowed=fsm_id):
                    self.assertEqual(
                        w.bundle.dispatch("switch_mode_expert", {"fsm_id": fsm_id})["ret"], 0
                    )
            self.assertEqual(len(expert.calls), 4)
            denied_cases = (
                ("missing", {}),
                ("none", {"fsm_id": None}),
                ("2", {"fsm_id": 2}),
                ("3", {"fsm_id": 3}),
                ("4", {"fsm_id": 4}),
                ("500", {"fsm_id": 500}),
                ("801", {"fsm_id": 801}),
                ("abc", {"fsm_id": "abc"}),
                ("bool_false", {"fsm_id": False}),
                ("bool_true", {"fsm_id": True}),
            )
            for label, payload in denied_cases:
                with self.subTest(phase="held", denied=label):
                    self.assertIn(
                        "保持中",
                        w.bundle.dispatch("switch_mode_expert", dict(payload))["error"],
                    )
            self.assertEqual(len(expert.calls), 4)
        finally:
            job = w.card.job
            w.call("stop_move")
            w.resume()
            if job and job.worker:
                job.worker.join(2)
        self.assert_release(w)

        w = self.world()
        w.pause_at(lambda f: w.card.state["state"] == "turning" and f.yaw > .05)
        reply = w.turn(30)
        w.wait()
        try:
            self.assertEqual(
                w.bundle.dispatch("switch_mode_expert", {"fsm_id": 1})["ret"], 0
            )
            self.assertEqual(w.clients["switch_mode_expert"].calls, ["switch_mode_expert"])
            self.assertIn(
                "正在转动",
                w.bundle.dispatch("switch_mode_expert", {"fsm_id": 801})["error"],
            )
        finally:
            w.resume()
        w.terminal(reply, "completed")
        self.assert_release(w)

    def test_switch_mode_expert_damp_while_held_triggers_immediate_zero(self):
        w = self.world()
        w.held(30)
        w.clients["switch_mode_expert"].on_call = lambda: setattr(w, "fsm_id", 1)
        worker = w.card.job.worker
        mark = len(w.frames)
        held_yaw = w.frames[-1].yaw
        self.assertEqual(w.bundle.dispatch("switch_mode_expert", {"fsm_id": 1})["ret"], 0)
        self.assertEqual(w.fsm_id, 1)
        w.resume()
        worker.join(2)
        self.assertFalse(worker.is_alive())
        tail = w.frames[mark:]
        self.assertEqual(len(tail), 5)
        self.assertTrue(all(f.weight == 0. for f in tail))
        self.assertTrue(all(f.yaw == held_yaw for f in tail))
        self.assertAlmostEqual(tail[0].t - w.frames[mark - 1].t, .01)
        self.assertEqual(w.call("status")["state"], "failed")
        self.assert_release(w)
        self.assertTrue(w.notices.empty())

    def test_base_actions_route_only_stop_move_through_bundle(self):
        w = self.world()
        seen = []
        orig = w.point.dispatch_base
        def spy(plugin, action, args):
            seen.append((plugin, action))
            return orig(plugin, action, args)
        with patch.object(w.point, "dispatch_base", side_effect=spy):
            self.assertIn("confirm=true", w.call("turn", yaw_deg=10)["error"])
            self.assertEqual(seen, [])
            w.terminal(w.turn(), "completed")
            self.assertEqual(len(seen), 1)
            self.assertIsInstance(seen[0][0], waist.WaistController)
            self.assertEqual(seen[0][1], "turn")
            seen.clear()
            self.assertEqual(w.call("stop_move")["ret"], 0)
            self.assertEqual(seen, [(w.card, "stop_move")])
        self.assert_release(w)

    def test_subscriber_count_missing_attribute_fails_turn_with_zero_frames(self):
        expected = "unitree_sdk2py 的发布者内部结构已变化，无法确认 rt/arm_sdk 是否有订阅者，请核对 SDK 版本"
        for label, pub in (
            ("missing_channel", NS()),
            ("missing_writer", NS(_ChannelPublisher__channel=NS())),
            ("missing_count", NS(_ChannelPublisher__channel=NS(_Channel__writer=NS()))),
        ):
            with self.subTest(case=label):
                channel = arm_sdk.ArmSdkChannel(grippers=False, waist=True)
                channel._arm_pub = pub
                with self.assertRaises(RuntimeError) as cm:
                    _ = channel.subscriber_count
                self.assertEqual(str(cm.exception), expected)
                self.assertIsInstance(cm.exception.__cause__, AttributeError)

        w = self.world()
        w.stream._arm_observer = object()
        w.writer = NS()
        result = w.terminal(w.turn(), "error")
        self.assertIn(expected, result["message"])
        self.assertEqual(w.attempts, [])
        self.assertEqual(w.frames, [])
        self.assertIn(("closed", w.now), w.events)

    def test_unconfirmed_zero_recovery_requires_verified_start(self):
        # 普通空闲状态下 start 不检查反馈。
        w = World(self)
        w.fsm_id, w.mode, w.low_age = 1, 1, 1.0
        self.assertEqual(w.call("start"), {"state": "ready"})

        w = self.world()
        w.fail = lambda yaw, weight: bool(w.frames) and weight == 0
        with patch("builtins.print"):
            failed = w.terminal(w.turn(), "error", busy=True)
        locked_state = dict(w.card.state)
        self.assertIn("再用 start 重新启用腰部卡", failed["message"])
        w.fail = lambda yaw, weight: False

        # stop 不清除锁定，turn 和 loco 仍被拒绝。
        self.assertEqual(w.call("stop"), {"state": "idle"})
        self.assertIs(w.card.enabled, False)
        self.assertEqual(w.card.state, locked_state)
        self.assertEqual(w.turn()["error"], locked_state["message"])
        self.assertEqual(w.call("move", "loco")["error"], locked_state["message"])

        # fsm_mode=1、FSM=1、反馈过期以及取反馈异常，start 均拒绝且保持锁定。
        for label, patcher, reason in (
            ("fsm_mode_1", lambda: patch.object(w, "mode", 1), "fsm_mode"),
            ("fsm_1", lambda: patch.object(w, "fsm_id", 1), "500"),
            ("low_stale", lambda: patch.object(w, "low_age", .101), "LowState"),
            ("fsm_stale", lambda: patch.object(w, "fsm_age", .101), "FSM"),
            ("snapshot_error", lambda: patch.object(w.low, "snapshot", side_effect=RuntimeError("sensor down")),
             "sensor down"),
        ):
            with self.subTest(case=label), patcher():
                w.card.enabled = True
                res = w.call("start")
                self.assertIn("error", res)
                self.assertIn(reason, res["error"])
                self.assertIn(waist.RECOVERY, res["error"])
                self.assertIs(w.card.enabled, False)
                self.assertEqual(w.card.state, locked_state)
                self.assertEqual(w.turn()["error"], locked_state["message"])
                self.assertEqual(w.call("move", "loco")["error"], locked_state["message"])

        # 恢复 FSM 500 且 fsm_mode=0 后，start 解除锁定，turn 与 loco move 恢复正常。
        self.assertEqual(w.call("start"), {"state": "ready"})
        self.assertIs(w.card.enabled, True)
        self.assertEqual(w.call("status"), {"state": "idle", "busy": False})
        self.assertEqual(w.call("move", "loco")["ret"], 0)
        w.frames.clear()
        w.terminal(w.turn(15, duration_s=.5), "completed")
        self.assert_release(w)

        # 正在 held 时调用 start 不影响保持。
        w = self.world()
        w.held(20)
        w.mode = 1
        self.assertEqual(w.call("start"), {"state": "ready"})
        w.mode = 0
        status = w.call("status")
        self.assertEqual((status["state"], status["busy"], status["held"]), ("held", True, True))
        self.assertIsNotNone(w.card.job)
        self.assertIn("保持中", w.call("move", "loco")["error"])
        center = w.call("center")
        w.resume()
        w.terminal(center, "completed")
        self.assert_release(w)

    def test_held_explicit_keep_false_returns_and_handback(self):
        # 保持 30° 时显式传 keep=False：到 40°、保持约 0.5 秒、回到起始角、权重归零、只报一次 completed。
        w = self.world()
        w.motors[12].q = -.05
        w.held(30)
        mark = len(w.frames)
        reply = w.turn(10, keep=False, hold_s=.5)
        w.resume(lambda f: w.card.state["state"] == "returning")
        self.assertNotIn("held", w.call("status"))
        self.assertTrue(w.notices.empty())
        w.resume()
        result = w.terminal(reply, "completed", busy=False)
        self.assertEqual(result["target_yaw_deg"], 40.)
        self.assertEqual(result["measured_yaw_deg"], 40.)
        self.assertNotIn("held", result)
        self.assertTrue(w.notices.empty())
        at_target = [f for f in w.frames[mark:] if math.isclose(f.yaw, math.radians(40), abs_tol=1e-9)]
        self.assertEqual(len(at_target), 51)
        self.assertAlmostEqual(at_target[-1].t - at_target[0].t, .5, delta=.011)
        self.assertAlmostEqual(w.frames[-1].yaw, -.05)
        self.assert_release(w)
        status = w.call("status")
        self.assertIs(status["busy"], False)
        self.assertNotIn("held", status)
        self.assertEqual(w.call("move", "loco")["ret"], 0)
        self.assertEqual(w.call("execute", "arm")["ret"], 0)

        # 省略 keep 仍保持；keep=True 仍保持；keep=None 报错且继续保持；相对累计超限拒绝且继续保持。
        w = self.world()
        w.held(30)
        self.assertIn("布尔值", w.turn(5, keep=None)["error"])
        self.assertIn("累计", w.turn(120, keep=False)["error"])
        self.assertEqual((w.call("status")["state"], w.call("status")["held"]), ("held", True))
        for extra, expected in (({}, 40.), ({"keep": True}, 50.)):
            reply = w.turn(10, duration_s=.5, **extra)
            w.resume(lambda f: w.card.state["state"] == "held")
            done = w.terminal(reply, "completed", busy=False)
            self.assertEqual(done["target_yaw_deg"], expected)
            self.assertTrue(done["held"])
            status = w.call("status")
            self.assertEqual((status["state"], status["busy"], status["held"]), ("held", True, True))
        center = w.call("center")
        w.resume()
        w.terminal(center, "completed")
        self.assert_release(w)

        # 这条路径中途 stop_move 报 cancelled 并回正。
        for phase in ("turning", "holding", "returning"):
            with self.subTest(stop_phase=phase):
                w = self.world()
                w.motors[12].q = -.05
                w.held(30)
                reply = w.turn(10, keep=False, hold_s=.5, duration_s=1.0)
                w.resume(lambda f: w.card.state["state"] == phase
                         and (phase != "turning" or f.yaw > math.radians(33)))
                w.call("stop_move")
                w.resume()
                result = w.terminal(reply, "cancelled", busy=False)
                self.assertEqual(result["state"], "stopped")
                self.assertAlmostEqual(w.frames[-1].yaw, -.05)
                status = w.call("status")
                self.assertIs(status["busy"], False)
                self.assertNotIn("held", status)
                self.assert_release(w)
                self.assertTrue(w.notices.empty())

    def test_acp_retries_zero_on_shutdown_and_two_normally(self):
        # 平时完成与取消均重试 2 次。
        w = self.world()
        w.terminal(w.turn(10, duration_s=.5), "completed", retries=2)
        self.assert_release(w)

        w = self.world()
        w.pause_at(lambda f: f.yaw > .05)
        reply = w.turn(20, duration_s=.5)
        w.wait()
        w.call("stop_move")
        w.resume()
        w.terminal(reply, "cancelled", retries=2)
        self.assert_release(w)

        # 驱动关闭时（deadline 不为 None）不再重试，retries 为 0。
        w = self.world()
        w.pause_at(lambda f: f.yaw > .05)
        reply = w.turn(20, duration_s=.5)
        w.wait()
        w.shutdown()
        w.terminal(reply, "cancelled", retries=0)
        self.assert_release(w)


if __name__ == "__main__":
    unittest.main()
