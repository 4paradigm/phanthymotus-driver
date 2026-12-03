"""Behavioral adapter tests; SDK substitutes follow documented ROSA signatures."""
import asyncio
from pathlib import Path
import tempfile
import threading
import unittest
from types import SimpleNamespace as Obj
from unittest.mock import patch

from device import CameraPlugin, DepthCameraPlugin, EstopSensorPlugin, JointsSensorPlugin, WorkerError
from cards import ModelPlugin, LocoStatePlugin, TimedLocoPlugin, MotionGate, BuiltinSkillPlugin
from test_worker import worker_module
from behavior import BehaviorBridge, current


def success(value=None):
    return Obj(value=value, error=None)


class View:
    def __init__(self, value):
        self.value = value
    def subscribe(self):
        return self
    async def __aenter__(self):
        return self
    async def __aexit__(self, *args):
        pass
    def __aiter__(self):
        async def values():
            yield Obj(kind="current", value=self.value)
        return values()


class MappingWorker:
    def __init__(self, replies):
        self.replies, self.calls = replies, []
    def call(self, method, **params):
        self.calls.append((method, params))
        value = self.replies.get(method, {})
        if isinstance(value, Exception):
            raise value
        return value


class AdapterTests(unittest.TestCase):
    def test_changing_odom_without_timestamp_is_not_suppressed(self):
        worker = MappingWorker({"chassis.odometry": {
            "twist": {"twist": {"linear": {"x": .1}}}}})
        card = LocoStatePlugin({}, "test", worker, None)
        first = card._read()
        worker.replies["chassis.odometry"] = {
            "twist": {"twist": {"linear": {"x": .2}}}}
        second = card._read()
        self.assertEqual(.1, first["twist"][0])
        self.assertEqual(.2, second["twist"][0])

    def test_odom_deduplicates_only_present_source_timestamp(self):
        worker = MappingWorker({"chassis.odometry": {"timestamp": 12}})
        card = LocoStatePlugin({}, "test", worker, None)
        self.assertIsNotNone(card._read())
        self.assertIsNone(card._read())
        worker.replies["chassis.odometry"]["timestamp"] = 13
        self.assertIsNotNone(card._read())

    def test_model_lifecycle_is_separate_from_resource_fetch(self):
        model = ModelPlugin({"urdf_path": "/nonexistent/test-y1.urdf"})
        for urdf in (None, '<robot name="test"/>'):
            model.urdf = urdf
            self.assertEqual({"state": "ready"}, model.dispatch("start", {}))
            self.assertEqual({"state": "idle"}, model.dispatch("stop", {}))
            result = model.dispatch("model", {})
            if urdf is None:
                self.assertFalse(result["available"])
            else:
                self.assertEqual({"urdf": urdf}, result)

    def test_odom_preserves_unknown_axes_and_covariance(self):
        raw = {"frame_id": "odom", "child_frame_id": "base_link",
               "pose": {"pose": {"position": {"x": 3}}, "covariance": [2]*36},
               "twist": {"twist": {"linear": {"x": .1, "y": .2}, "angular": {"z": .3}}}}
        card = LocoStatePlugin({}, "test", MappingWorker({"chassis.odometry": raw}), None)
        data = card._read()
        self.assertEqual([.1, .2, None, None, None, .3], data["twist"])
        self.assertEqual("motus.odom/1", data["schema"])
        self.assertEqual(raw["pose"], data["pose"])
        self.assertEqual(raw, {k: v for k, v in data["vendor"].items() if k != "timing"})
        self.assertEqual("state/odom", card.get_tool()["topic_out"][1]["format"])
        self.assertEqual(["vx", "vy", "wz"], card._state()["odom_interface"]["provides"])

    def test_missing_estop_feedback_is_unknown(self):
        card = EstopSensorPlugin({}, "test", MappingWorker({}), None)
        self.assertIsNone(card._read()["estop"])
        card._worker = MappingWorker({"chassis.status": {"estop": True},
                                      "joints.status": WorkerError("offline")})
        result = card._read()
        self.assertIs(result["estop"], True)
        self.assertFalse(result["available"])
        self.assertIn("joints", result["errors"])

    def test_estop_combines_chassis_and_joint_sources(self):
        worker = MappingWorker({"chassis.status": {"estop": False},
                                "joints.status": {"statuses": [{"joint_id": "a", "estop": False}]}})
        card = EstopSensorPlugin({}, "test", worker, None)
        self.assertIs(card._read()["estop"], False)
        worker.replies["joints.status"]["statuses"][0]["estop"] = True
        self.assertIs(card._read()["estop"], True)

    def test_model_missing_is_explicit_not_fake_geometry(self):
        model = ModelPlugin({"urdf_path": "/nonexistent/test-y1.urdf"})
        self.assertFalse(model.dispatch("model", {})["available"])
        card = JointsSensorPlugin({}, "test", MappingWorker({}), None, model)
        self.assertEqual("data/json", card.get_tool()["topic_out"][0]["format"])
        self.assertIn("degraded", card._state())

    def test_real_model_enables_skeleton_and_checks_names(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robot.urdf'
            path.write_text('<robot name="test"><link name="a"/><link name="b"/><joint name="joint" type="revolute"><parent link="a"/><child link="b"/></joint></robot>')
            model = ModelPlugin({"urdf_path": str(path)})
            worker = MappingWorker({"joints.latest": {"states": [{"joint_id": "joint", "position": .4, "velocity": None}]}})
            card = JointsSensorPlugin({}, "test", worker, None, model)
            self.assertEqual(["data/json", "sensor/skeleton"], [p["format"] for p in card.get_tool()["topic_out"]])
            joint = card._read()["joints"][0]
            self.assertEqual(.4, joint["q"])
            self.assertNotIn("dq", joint)
            worker.replies["joints.latest"]["states"][0]["joint_id"] = "wrong"
            self.assertEqual("wrong", card._read()["joint_state"]["name"][0])
            self.assertIn("mismatch", card._state()["degraded"])

    def test_camera_stop_only_releases_its_own_stream(self):
        worker = MappingWorker({})
        rgb = CameraPlugin({"stream_id": "color"}, "test", worker, None)
        depth = DepthCameraPlugin({"depth_stream_id": "depth"}, "test", worker, None)
        rgb.stop()
        self.assertEqual(("camera.stop_streams", {"camera_id": "camera-head-rgbd", "streams": ["color"]}), worker.calls[-1])
        depth.stop()
        self.assertEqual(["depth"], worker.calls[-1][1]["streams"])
        self.assertEqual("camera_depth", depth.get_tool()["name"])

    def test_skill_parameters_and_lift_units_fail_before_rpc(self):
        worker = MappingWorker({})
        lift = BuiltinSkillPlugin({}, worker, "lift", "Lift", "torso")
        out = lift.dispatch("move", {"target_height": .4, "confirm_motion": True})
        self.assertEqual("error", out["state"])
        self.assertEqual([], worker.calls)
        lift.config = {"native_units_per_m": 1000, "min_height_m": 0, "max_height_m": .85}
        self.assertEqual({"targetHeight": 400}, lift._instruction({"target_height": .4}))
        with self.assertRaises(ValueError):
            lift._instruction({"target_height": 1})
        nav = BuiltinSkillPlugin({}, worker, "nav", "Navigation", "base")
        instruction = nav._instruction({"x": 1, "y": 2, "yaw": .3})
        self.assertFalse(instruction["ignoreCollision"])
        self.assertEqual(.1, instruction["linearSpeed"])
        self.assertIn("move_to", nav.get_tool()["inputSchema"]["x-completion"]["actions"])

    def test_timed_move_finishes_only_after_stop_feedback(self):
        worker = MappingWorker({"chassis.status": {"moving": False}})
        notifications, done = [], threading.Event()
        def notify(*args):
            notifications.append(args)
            done.set()
        gate = MotionGate()
        card = TimedLocoPlugin({}, worker, gate, notify)
        out = card.dispatch("move", {"vx": .05, "vy": 0, "vyaw": 0,
                                     "duration": .03, "confirm_motion": True})
        self.assertEqual("moving", out["state"])
        self.assertTrue(done.wait(2))
        self.assertEqual("completed", notifications[0][1])
        self.assertIn("chassis.stop", [m for m, p in worker.calls])
        self.assertIsNone(gate.owner)

    def test_timed_move_does_not_report_completion_on_stop_failure(self):
        worker = MappingWorker({"chassis.stop": WorkerError("stop failed")})
        notifications, done = [], threading.Event()
        def notify(*args):
            notifications.append(args)
            done.set()
        gate = MotionGate()
        card = TimedLocoPlugin({}, worker, gate, notify)
        card.dispatch("move", {"vx": 0, "vy": 0, "vyaw": 0, "duration": .01, "confirm_motion": True})
        self.assertTrue(done.wait(2))
        self.assertEqual("error", notifications[0][1])
        self.assertIsNotNone(gate.owner)

    def test_navigation_ownership_blocks_direct_drive(self):
        gate = MotionGate()
        gate.claim("nav_action")
        worker = MappingWorker({})
        card = TimedLocoPlugin({}, worker, gate)
        out = card.dispatch("drive", {"vx": 0, "vy": 0, "wz": 0, "confirm_motion": True})
        self.assertEqual("error", out["state"])
        self.assertEqual([], worker.calls)


class WorkerAdapterTests(unittest.IsolatedAsyncioTestCase):
    def backend(self):
        backend = worker_module.RosaBackend.__new__(worker_module.RosaBackend)
        backend._camera_entities = {}
        backend._camera_locks = {}
        backend._camera_open = {}
        backend._camera_streams = {}
        backend._rosa_call_lock = asyncio.Lock()
        return backend

    async def test_camera_shared_rgb_depth_stop(self):
        class Camera:
            def __init__(self): self.calls = []
            async def open(self): self.calls.append("open"); return success()
            async def start_streams(self, ids): self.calls.append(("start", ids)); return success()
            async def stop_streams(self, ids): self.calls.append(("stop", ids)); return success()
            async def close(self): self.calls.append("close"); return success()
        backend, camera = self.backend(), Camera()
        backend._camera_entities["head"] = camera
        await backend.dispatch("camera.start", {"camera_id": "head", "streams": ["color"]})
        await backend.dispatch("camera.start", {"camera_id": "head", "streams": ["depth"]})
        await backend.dispatch("camera.stop_streams", {"camera_id": "head", "streams": ["color"]})
        self.assertTrue(backend._camera_open["head"])
        self.assertEqual({"depth"}, backend._camera_streams["head"])
        self.assertNotIn("close", camera.calls)
        await backend.dispatch("camera.stop_streams", {"camera_id": "head", "streams": ["depth"]})
        self.assertEqual("close", camera.calls[-1])

    async def test_missing_state_times_out_and_closes_subscription(self):
        closed = []
        class Missing(View):
            def __aiter__(self):
                async def wait():
                    await asyncio.Event().wait()
                    yield None
                return wait()
            async def __aexit__(self, *args): closed.append(True)
        with self.assertRaises(asyncio.TimeoutError):
            await current(Missing(None), timeout=.01)
        self.assertEqual([True], closed)

    async def test_chassis_status_and_odometry_use_documented_views(self):
        backend = self.backend()
        backend._chassis = Obj(observe_status=lambda: View({"moving": False}),
                               observe_odometry=lambda: View({"child_frame_id": "base"}))
        self.assertEqual({"moving": False}, await backend.dispatch("chassis.status", {}))
        self.assertEqual({"child_frame_id": "base"}, await backend.dispatch("chassis.odometry", {}))

    async def test_behavior_discovers_version_and_waits_for_terminal(self):
        bridge = BehaviorBridge.__new__(BehaviorBridge)
        bridge.unwrap = worker_module.RosaBackend._unwrap
        bridge.jsonable = worker_module._jsonable
        bridge.jobs, bridge.lock = {}, asyncio.Lock()
        bridge.SkillRef = bridge.CreateWorkflowInput = lambda **kwargs: Obj(**kwargs)
        skills = [Obj(package_id="actual.vendor", metadata=Obj(skill_id="Navigation", version=2))]
        async def list_skills(tags): return success(skills)
        created, stopped = [], []
        async def create(value): created.append(value); return success(Obj(id="wf1"))
        async def start(ident): return success()
        async def stop(ident): stopped.append(ident); return success()
        state = Obj(skill_status=Obj(state=Obj(name="running"), result=None, progress=None))
        bridge.catalog = Obj(list_skills=list_skills)
        bridge.repository = Obj(create_workflow=create)
        bridge.scheduler = Obj(start_workflow=start, stop_workflow=stop,
                               pause_workflow=start, resume_workflow=start,
                               observe_workflow_status=lambda ident: View(state))
        out = await bridge.dispatch("skills.start", {"action_id": "a", "skill": "Navigation", "instruction": {"operation": "navigateTo"}})
        self.assertEqual("running", out["state"])
        self.assertEqual("actual.vendor", created[0].skill_ref.package_id)
        self.assertEqual(2, created[0].skill_ref.version)
        with self.assertRaises(RuntimeError):
            await bridge.dispatch("skills.start", {"action_id": "b", "skill": "Navigation", "instruction": {}})
        state.skill_status.state.name = "succeeded"
        self.assertEqual("succeeded", (await bridge.dispatch("skills.status", {"action_id": "a"}))["state"])
        with self.assertRaisesRegex(ValueError, "unknown_action_id"):
            await bridge.dispatch("skills.stop", {"action_id": "foreign"})

class ReferenceContractTests(unittest.TestCase):
    def test_shared_names_and_supported_actions_exist_in_reference_drivers(self):
        import ast
        root = Path(__file__).resolve().parents[2]
        tianyi = ast.parse((root / 'x-humanoid/tianyi2.0/device.py').read_text())
        g1 = ast.parse((root / 'unitree/g1/device.py').read_text())
        def strings(tree):
            return {node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and isinstance(node.value, str)}
        reference = strings(tianyi) | strings(g1)
        for name in ('loco', 'arm', 'camera_head', 'camera_depth', 'laser_scan', 'imu', 'joints', 'estop', 'model', 'nav'):
            self.assertIn(name, reference)
        for action in ('move', 'stop_move', 'move_pos', 'move_to', 'cancel'):
            self.assertIn(action, reference)

    def test_all_enabled_cards_have_unique_names_and_correct_physical_roles(self):
        import yaml
        from device import build_plugins
        root = Path(__file__).parent
        config = yaml.safe_load((root/'config.yaml').read_text())
        config['worker']['backend'] = 'rosa_rpc'
        cards = [p.get_tool() for p in build_plugins(config, 'test', None)]
        names = [c['name'] for c in cards]
        self.assertEqual(len(names), len(set(names)))
        self.assertNotIn('camera_head_depth', names)
        self.assertNotIn('lidar_cloud', names)
        roles = {c['name']: c['type'] for c in cards}
        self.assertEqual('resource', roles['model'])
        self.assertEqual('sensor', roles['loco_state'])
        self.assertEqual('actuator', roles['nav'])
        self.assertEqual('actuator', roles['lift'])

class CameraProfileTests(unittest.IsolatedAsyncioTestCase):
    async def test_depth_stream_discovery_uses_real_id_and_supported_profile(self):
        class Camera:
            def __init__(self): self.profile, self.started = None, None
            async def get_device_info(self):
                return success(Obj(supported_streams=[Obj(stream_id='native-depth', type=Obj(name='depth'), viewpoint=Obj(name='center'))]))
            async def open(self): return success()
            async def list_supported_stream_profiles(self):
                return success([Obj(stream_id='native-depth', width=640, height=480, encoding='16UC1', frame_rate=15)])
            async def set_stream_profile(self, profile): self.profile = profile; return success()
            async def start_streams(self, streams): self.started = streams; return success()
        backend, camera = WorkerAdapterTests.backend(self), Camera()
        backend._camera_entities['head'] = camera
        out = await backend.dispatch('camera.start', {'camera_id': 'head', 'stream_type': 'depth'})
        self.assertEqual(['native-depth'], out['streams'])
        self.assertEqual(['native-depth'], camera.started)
        self.assertEqual(640, camera.profile.width)

    async def test_unsupported_profile_closes_new_camera(self):
        class Camera:
            def __init__(self): self.closed = False
            async def open(self): return success()
            async def list_supported_stream_profiles(self): return success([])
            async def close(self): self.closed = True; return success()
        backend, camera = WorkerAdapterTests.backend(self), Camera()
        backend._camera_entities['head'] = camera
        with self.assertRaisesRegex(ValueError, 'no_supported'):
            await backend.dispatch('camera.start', {'camera_id': 'head', 'streams': ['depth'], 'stream_type': 'depth'})
        self.assertTrue(camera.closed)
        self.assertFalse(backend._camera_open['head'])

    async def test_camera_capture_wait_does_not_block_chassis_stop(self):
        started, release = asyncio.Event(), asyncio.Event()
        class Camera:
            async def capture_frame(self, stream):
                started.set()
                await release.wait()
                return success(Obj(data=b'x', width=1, height=1, step=1, encoding='mono8'))
        backend = WorkerAdapterTests.backend(self)
        backend._camera_entities['head'] = Camera()
        backend._camera_for('head')
        backend._camera_open['head'] = True
        backend._camera_streams['head'] = {'color'}
        async def stop(): return success()
        backend._chassis = Obj(stop=stop)
        task = asyncio.create_task(backend.dispatch('camera.capture_frame', {'camera_id': 'head', 'stream_id': 'color'}))
        await started.wait()
        try:
            out = await asyncio.wait_for(backend.dispatch('chassis.stop', {}), timeout=.1)
            self.assertTrue(out['accepted'])
        finally:
            release.set()
            await task


class SkillCancellationTests(unittest.TestCase):
    def test_cancel_before_start_prevents_sdk_execution(self):
        worker, gate = MappingWorker({}), MotionGate()
        notifications = []
        card = BuiltinSkillPlugin({}, worker, 'nav', 'Navigation', 'base', gate=gate,
                                  notify=lambda *args: notifications.append(args))
        with patch('cards.threading.Thread') as thread:
            out = card.dispatch('move_to', {'x': 1, 'y': 2, 'yaw': 0, 'confirm_motion': True})
            self.assertEqual('running', out['state'])
            self.assertEqual('cancelling', card.dispatch('cancel', {})['state'])
            kwargs = thread.call_args.kwargs
        kwargs['target'](*kwargs['args'])
        self.assertEqual([], worker.calls)
        self.assertEqual('cancelled', notifications[0][1])
        self.assertIsNone(gate.owner)

class SkillLifecycleTests(unittest.TestCase):
    CASES = (('nav', 'Navigation', 'base', 'move_to', {'x': 1, 'y': 2, 'yaw': 0}),
             ('localization', 'Localization', 'base', 'localize', {}),
             ('lift', 'Lift', 'torso', 'move', {'target_height': .4}))

    def make_card(self, case, replies=None):
        name, skill, resource, _, _ = case
        worker, gate = MappingWorker(replies or {}), MotionGate()
        card = BuiltinSkillPlugin({'native_units_per_m': 1000, 'min_height_m': 0,
                                   'max_height_m': .85}, worker, name, skill, resource,
                                  gate=gate, notify=lambda *args: None)
        return card, worker, gate

    def test_idle_lifecycle_for_all_skills_has_no_hardware_side_effects(self):
        for case in self.CASES:
            with self.subTest(skill=case[1]):
                card, worker, gate = self.make_card(case)
                self.assertEqual({'state': 'ready'}, card.dispatch('start', {}))
                self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
                self.assertEqual({'state': 'ready'}, card.start())
                self.assertEqual({'state': 'idle'}, card.stop())
                self.assertEqual([], worker.calls)

    def test_stop_requests_cancel_but_keeps_ownership_until_terminal(self):
        for case in self.CASES:
            with self.subTest(skill=case[1]):
                card, worker, gate = self.make_card(case, {'skills.status': {'state': 'stopped'}})
                card.active, card.started = 'owned-action', True
                gate.claim(card.active)
                out = card.dispatch('stop', {})
                self.assertEqual('idle', out['state'])
                self.assertEqual('cancelling', out['physical_state'])
                self.assertFalse(out['terminal_confirmed'])
                self.assertTrue(card.cancel_requested.is_set())
                self.assertEqual(('skills.stop', {'action_id': 'owned-action'}), worker.calls[0])
                self.assertEqual('owned-action', card.active)
                self.assertEqual('owned-action', gate.owner)
                card.dispatch('start', {})
                self.assertTrue(card.cancel_requested.is_set())
                self.assertEqual('stopped', card.dispatch('action_status', {})['state'])
                self.assertIsNone(card.active)
                self.assertIsNone(gate.owner)

    def test_failed_stop_is_not_reported_as_idle_or_physical_completion(self):
        for case in self.CASES:
            with self.subTest(skill=case[1]):
                card, worker, gate = self.make_card(case, {'skills.stop': WorkerError('offline')})
                card.active, card.started = 'owned-action', True
                gate.claim(card.active)
                out = card.stop()
                self.assertEqual('error', out['state'])
                self.assertEqual('unknown', out['physical_state'])
                self.assertEqual('owned-action', out['action_id'])
                self.assertEqual('owned-action', gate.owner)
                self.assertEqual('owned-action', card.active)

    def test_lifecycle_stop_before_worker_start_prevents_execution(self):
        for case in self.CASES:
            with self.subTest(skill=case[1]):
                card, worker, gate = self.make_card(case)
                with patch('cards.threading.Thread') as thread:
                    out = card.dispatch(case[3], {**case[4], 'confirm_motion': True})
                    self.assertEqual('running', out['state'])
                    self.assertEqual('idle', card.dispatch('stop', {})['state'])
                    kwargs = thread.call_args.kwargs
                kwargs['target'](*kwargs['args'])
                self.assertEqual([], worker.calls)
                self.assertIsNone(card.active)
                self.assertIsNone(gate.owner)

class LocoLifecycleTests(unittest.TestCase):
    def test_canvas_stop_cancels_refresh_and_waits_for_physical_feedback(self):
        self._assert_stop_cancels_refresh('stop')

    def test_stop_move_cancels_refresh_and_waits_for_physical_feedback(self):
        self._assert_stop_cancels_refresh('stop_move')

    def _assert_stop_cancels_refresh(self, action):
        driven, stop_feedback, done = threading.Event(), threading.Event(), threading.Event()
        class Worker(MappingWorker):
            def call(self, method, **params):
                out = super().call(method, **params)
                if method == 'chassis.drive':
                    driven.set()
                if method == 'chassis.status':
                    return {'moving': not stop_feedback.is_set()}
                return out
        worker, gate, notifications = Worker({}), MotionGate(), []
        def notify(*args):
            notifications.append(args)
            done.set()
        card = TimedLocoPlugin({}, worker, gate, notify)
        out = card.dispatch('move', {'vx': .05, 'vy': 0, 'vyaw': 0,
                                     'duration': 60, 'confirm_motion': True})
        try:
            self.assertTrue(driven.wait(1))
            stopped = card.dispatch(action, {})
            if action == 'stop':
                self.assertEqual('idle', stopped['state'])
                self.assertEqual('stopping', stopped['physical_state'])
                self.assertFalse(stopped['terminal_confirmed'])
            else:
                self.assertEqual('stopped', stopped['state'])
            self.assertEqual(out['action_id'], gate.owner)
            self.assertFalse(done.is_set())
            self.assertTrue(card._active[1].is_set())
            stop_index = next(i for i, (method, _) in enumerate(worker.calls) if method == 'chassis.stop')
        finally:
            stop_feedback.set()
            self.assertTrue(done.wait(2))
        self.assertNotIn('chassis.drive', [method for method, _ in worker.calls[stop_index:]])
        self.assertEqual('cancelled', notifications[0][1])
        self.assertIsNone(gate.owner)

    def test_stop_failure_retains_cancellation_and_ownership(self):
        worker = MappingWorker({'chassis.stop': WorkerError('offline')})
        gate = MotionGate()
        card = TimedLocoPlugin({}, worker, gate)
        cancelled = threading.Event()
        card._active = ('cruzr_move_owned', cancelled)
        gate.claim('cruzr_move_owned')
        out = card.stop()
        self.assertEqual('error', out['state'])
        self.assertEqual('unknown', out['physical_state'])
        self.assertTrue(cancelled.is_set())
        self.assertEqual('cruzr_move_owned', gate.owner)

    def test_idle_lifecycle_stop_does_not_brake_another_cards_navigation(self):
        worker, gate = MappingWorker({}), MotionGate()
        card = TimedLocoPlugin({}, worker, gate)
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        gate.claim('cruzr_nav_owned')
        self.assertEqual({'state': 'idle'}, card.stop())
        self.assertEqual([], worker.calls)
        self.assertEqual('cruzr_nav_owned', gate.owner)

    def test_idle_stop_move_does_not_brake_another_cards_workflow(self):
        for owner in (None, 'cruzr_nav_owned', 'cruzr_localization_owned'):
            with self.subTest(owner=owner):
                worker, gate = MappingWorker({}), MotionGate()
                card = TimedLocoPlugin({}, worker, gate)
                if owner is not None:
                    gate.claim(owner)
                self.assertEqual({'state': 'idle'}, card.dispatch('stop_move', {}))
                self.assertEqual([], worker.calls)
                self.assertEqual(owner, gate.owner)

    def test_stale_active_record_does_not_override_another_cards_ownership(self):
        for action in ('stop', 'stop_move'):
            with self.subTest(action=action):
                worker, gate = MappingWorker({}), MotionGate()
                card = TimedLocoPlugin({}, worker, gate)
                cancelled = threading.Event()
                card._active = ('cruzr_move_already_completed', cancelled)
                gate.claim('cruzr_nav_owned')
                self.assertEqual({'state': 'idle'}, card.dispatch(action, {}))
                self.assertFalse(cancelled.is_set())
                self.assertEqual([], worker.calls)
                self.assertEqual('cruzr_nav_owned', gate.owner)

    def test_stop_move_failure_retains_cancellation_and_ownership(self):
        worker, gate = MappingWorker({'chassis.stop': WorkerError('offline')}), MotionGate()
        card = TimedLocoPlugin({}, worker, gate)
        cancelled = threading.Event()
        card._active = ('cruzr_move_owned', cancelled)
        gate.claim('cruzr_move_owned')
        out = card.dispatch('stop_move', {})
        self.assertEqual('error', out['state'])
        self.assertFalse(out['terminal_confirmed'])
        self.assertTrue(cancelled.is_set())
        self.assertEqual('cruzr_move_owned', gate.owner)

class SensorLifecycleTests(unittest.TestCase):
    def test_start_ack_is_running_while_info_preserves_loading_or_error(self):
        from device import ImuSensorPlugin, LidarSensorPlugin
        worker = MappingWorker({'camera.start': {'streams': ['rgb-native']}})
        cards = [CameraPlugin({}, 'test', worker, None),
                 DepthCameraPlugin({}, 'test', worker, None),
                 ImuSensorPlugin({}, 'test', worker, None),
                 JointsSensorPlugin({}, 'test', worker, None),
                 EstopSensorPlugin({}, 'test', worker, None),
                 LidarSensorPlugin({}, 'test', worker, None)]
        for card in cards:
            with self.subTest(card=type(card).__name__):
                with patch.object(card, '_ensure_ros'), patch('device.threading.Thread') as thread:
                    thread.return_value.is_alive.return_value = False
                    out = card.dispatch('start', {})
                    self.assertEqual('running', out['state'])
                    self.assertEqual('loading', out['data_state'])
                    self.assertEqual('loading', card.dispatch('info', {})['state'])
                    self.assertEqual('running', card.dispatch('start', {})['state'])
                    card._last_error = 'sensor disconnected'
                    self.assertEqual('error', card.dispatch('info', {})['state'])
                    stopped = card.dispatch('stop', {})
                    self.assertEqual('idle', stopped['state'])
                    self.assertEqual('error', stopped['data_state'])
                    self.assertEqual('sensor disconnected', stopped['message'])


class CameraStreamOwnershipTests(unittest.IsolatedAsyncioTestCase):
    async def test_depth_first_rgb_second_owns_only_requested_stream(self):
        class Camera:
            async def open(self): return success()
            async def set_stream_profile(self, profile): return success()
            async def start_streams(self, streams): return success()
            async def stop_streams(self, streams): return success()
            async def close(self): return success()
            async def list_supported_stream_profiles(self):
                return success([Obj(stream_id='a-depth', width=640, height=480,
                                    encoding='16UC1', frame_rate=5)])
        backend = WorkerAdapterTests.backend(self)
        backend._camera_entities['head'] = Camera()
        replies = []
        class Worker:
            def call(self, method, **params):
                return replies.pop(0)
        worker = Worker()
        depth = DepthCameraPlugin({'camera_id': 'head', 'depth_stream_id': 'a-depth'}, 'test', worker, None)
        rgb = CameraPlugin({'camera_id': 'head', 'stream_id': 'z-rgb'}, 'test', worker, None)
        for card in (depth, rgb):
            response = await backend.dispatch('camera.start', {
                'camera_id': 'head', 'streams': [card._stream_id], 'stream_type': card._stream_type})
            replies.append(response)
            with patch.object(card, '_ensure_ros'), patch('device.threading.Thread'):
                card.start()
        self.assertEqual('a-depth', depth._stream_id)
        self.assertEqual('z-rgb', rgb._stream_id)
        self.assertEqual({'a-depth', 'z-rgb'}, backend._camera_streams['head'])
        # Stop RGB through the card, feeding the actual request into the worker.
        calls = []
        def stop_call(method, **params):
            calls.append((method, params))
            return {}
        with patch.object(worker, 'call', side_effect=stop_call):
            rgb.stop()
        self.assertEqual(['z-rgb'], calls[0][1]['streams'])
        await backend.dispatch(calls[0][0], calls[0][1])
        self.assertEqual({'a-depth'}, backend._camera_streams['head'])
        self.assertTrue(backend._camera_open['head'])

class JointsDualOutputTests(unittest.TestCase):
    def test_bundled_model_matches_real_joint_names_without_network(self):
        model = ModelPlugin({})
        self.assertIsNotNone(model.urdf)
        self.assertEqual('prismatic', model.joint_types['prismatic_joint'])
        self.assertEqual(19, len(model.joint_names))
        self.assertIn('L_wrist_roll_joint', model.joint_names)
        self.assertTrue(Path(model.path).is_file())

    def test_dual_ports_share_measurement_time_and_raw_survives_bad_model(self):
        import json
        import sys
        from unittest.mock import Mock
        worker = MappingWorker({'joints.latest': {'header': {'stamp': {'sec': 1, 'nanosec': 7}},
            'states': [{'joint_id': 'L_elbow_roll_joint', 'position': .4, 'velocity': .2},
                       {'joint_id': 'prismatic_joint', 'position': .38}]}})
        model = ModelPlugin({})
        card = JointsSensorPlugin({}, 'test', worker, None, model)
        card._skeleton_publisher = Mock()
        payload = card._read()
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(String=lambda: Obj(data=''))}):
            raw = json.loads(card._make_message(payload).data)
            skeleton = json.loads(card._skeleton_publisher.publish.call_args.args[0].data)
        self.assertEqual(['data/json','sensor/skeleton'], [p['format'] for p in card.get_tool()['topic_out']])
        self.assertEqual(raw['timestamp_ms'], skeleton['timestamp_ms'])
        self.assertEqual([.4,.38], raw['position'])
        self.assertEqual([.2,None], raw['velocity'])
        self.assertEqual(.38, skeleton['joints'][1]['q'])
        model.joint_names = {'wrong_model'}
        card._skeleton_publisher.reset_mock()
        payload = card._read()  # duplicate real source sample is intentionally suppressed
        worker.replies['joints.latest']['header']['stamp']['nanosec'] = 8
        payload = card._read()
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(String=lambda: Obj(data=''))}):
            raw = json.loads(card._make_message(payload).data)
        card._skeleton_publisher.publish.assert_not_called()
        self.assertEqual([.4,.38], raw['position'])
