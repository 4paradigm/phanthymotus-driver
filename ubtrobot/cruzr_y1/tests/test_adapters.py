"""Behavioral adapter tests; SDK substitutes follow documented ROSA signatures."""
from pathlib import Path
import tempfile
import threading
import unittest
from types import SimpleNamespace as Obj
from unittest.mock import patch

from device import CameraPlugin, DepthCameraPlugin, EstopSensorPlugin, JointsSensorPlugin, WorkerError
from cards import ModelPlugin, LocoStatePlugin, BaseDrivePlugin, MotionGate, BuiltinSkillPlugin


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
    def test_estop_aggregates_joint_trigger_and_does_not_claim_unobserved_arms_safe(self):
        from unittest.mock import Mock
        from native_backend import NativeBackend
        def run(joint_estop=False,missing=False,system_active=False,chassis_active=False):
            rpc=Mock()
            def call(board,service,method,args=None):
                if method=='GetStatus':return {'value':{'is_active':system_active,'trigger_sources':[]}}
                if method=='ObserveStatus':return {'current':{'estop':chassis_active,'fault':False}}
                if method=='GetJointIds':return {'ok':{'value':['joint-torso-lift']}}
                if missing:return {'stale':{'last':{'statuses':[{'joint_id':'joint-torso-lift','estop':False}]}}}
                return {'current':{'statuses':[{'joint_id':'joint-torso-lift','estop':joint_estop,'fault':False}]}}
            rpc.call.side_effect=call
            backend=NativeBackend(Mock(),rpc,Mock())
            return EstopSensorPlugin({},'test',MappingWorker({'estop.latest':backend.call('estop.latest',{})}),None)._read()
        idle=run()
        self.assertIsNone(idle['estop'])
        self.assertFalse(idle['available'])
        self.assertTrue(idle['any_source_available'])
        for side in ('left_arm','right_arm'):
            self.assertIn(side,idle['unknown_sources'])
            self.assertIsNone(idle['sources'][side]['estop'])
        joint=run(joint_estop=True)
        self.assertIs(joint['estop'],True)
        self.assertTrue(joint['sources']['joint:joint-torso-lift']['estop'])
        stale=run(missing=True)
        self.assertIsNone(stale['estop'])
        self.assertIn('joints',stale['unknown_sources'])
        self.assertIs(run(missing=True,system_active=True)['estop'],True)
        self.assertIs(run(missing=True,chassis_active=True)['estop'],True)

    def test_fault_is_judged_by_the_sources_that_report_one(self):
        from native_backend import NativeBackend
        def combine(**faults):
            sources = {name: {'available': True, 'estop': False, 'fault': fault} for name, fault in faults.items()}
            return NativeBackend._combine_safety(sources)['fault']
        self.assertIs(combine(system=None, chassis=False, left_arm=False), False)
        self.assertIsNone(combine(system=None, chassis=False, left_arm=None))
        self.assertIs(combine(system=None, chassis=None, left_arm=True), True)
        self.assertIsNone(combine(system=None))

    def test_estop_all_feedback_errors_are_unknown_not_false(self):
        from unittest.mock import Mock
        from native_backend import NativeBackend
        rpc=Mock();rpc.call.side_effect=TimeoutError('unavailable')
        result=NativeBackend(Mock(),rpc,Mock()).call('estop.latest',{})
        self.assertIsNone(result['estop'])
        self.assertIsNone(result['fault'])
        self.assertFalse(result['available'])
        self.assertFalse(result['any_source_available'])

    def test_arm_feedback_and_system_e_stop_complete_the_arm_coverage(self):
        from unittest.mock import Mock
        from native_backend import NativeBackend
        normal = {'left_arm': {'available': True, 'estop': False, 'fault': False},
                  'right_arm': {'available': True, 'estop': False, 'fault': False}}

        def run(system_active=False, arms=None, failure=False):
            rpc = Mock()

            def call(board, service, method, args=None):
                if method == 'GetStatus':
                    return {'value': {'is_active': system_active, 'trigger_sources': []}}
                if method == 'ObserveStatus':
                    return {'current': {'estop': False, 'fault': False}}
                if method == 'GetJointIds':
                    return {'ok': {'value': ['joint-torso-lift']}}
                return {'current': {'statuses': [
                    {'joint_id': 'joint-torso-lift', 'estop': False, 'fault': False}]}}

            rpc.call.side_effect = call
            factory = Mock()
            if failure:
                factory.arm_safety.side_effect = RuntimeError(
                    failure if isinstance(failure, str) else 'arm_feedback_unavailable')
            else:
                factory.arm_safety.return_value = normal if arms is None else arms
            return NativeBackend(Mock(), rpc, factory).call('estop.latest', {})

        idle = run()
        self.assertTrue(idle['coverage_complete'])
        self.assertTrue(idle['available'])
        self.assertIs(idle['estop'], False)
        self.assertIs(idle['fault'], False)
        self.assertEqual([], idle['unknown_sources'])
        self.assertEqual({'available': True, 'estop': False, 'fault': False},
                         idle['sources']['left_arm'])

        stopped = run(system_active=True)
        self.assertIs(stopped['estop'], True)
        self.assertIs(stopped['sources']['left_arm']['estop'], True)
        self.assertIs(stopped['sources']['right_arm']['estop'], True)

        local_estop = run(arms={'left_arm': {'available': True, 'estop': True, 'fault': False},
                               'right_arm': {'available': True, 'estop': False, 'fault': False}})
        self.assertIs(local_estop['estop'], True)
        self.assertIs(local_estop['sources']['left_arm']['estop'], True)

        faulty = run(arms={'left_arm': {'available': True, 'estop': False, 'fault': True},
                          'right_arm': {'available': True, 'estop': False, 'fault': False}})
        self.assertIs(faulty['fault'], True)

        missing = run(failure=True)
        self.assertFalse(missing['coverage_complete'])
        self.assertIsNone(missing['estop'])
        self.assertIn('left_arm', missing['unknown_sources'])
        self.assertIn('right_arm', missing['unknown_sources'])

        busy = run(failure='motor_query_busy')
        self.assertFalse(busy['coverage_complete'])
        self.assertIsNone(busy['estop'])
        self.assertIn('left_arm', busy['unknown_sources'])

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
                self.assertEqual(urdf, result["urdf"])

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


    def test_timed_move_finishes_only_after_stop_feedback(self):
        worker = MappingWorker({"chassis.status": {"moving": False}})
        notifications, done = [], threading.Event()
        def notify(*args):
            notifications.append(args)
            done.set()
        gate = MotionGate()
        card = BaseDrivePlugin({}, worker, gate, notify)
        out = card.dispatch("move", {"vx": .05, "vy": 0, "vyaw": 0,
                                     "duration": .1, "confirm_motion": True})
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
        card = BaseDrivePlugin({}, worker, gate, notify)
        card.dispatch("move", {"vx": 0, "vy": 0, "vyaw": 0, "duration": .1, "confirm_motion": True})
        self.assertTrue(done.wait(2))
        self.assertEqual("error", notifications[0][1])
        self.assertIsNotNone(gate.owner)

    def test_navigation_ownership_blocks_timed_move(self):
        gate = MotionGate()
        gate.claim("nav_action")
        worker = MappingWorker({})
        card = BaseDrivePlugin({}, worker, gate)
        out = card.dispatch("move", {'confirm_motion':True,"vx": 0, "vy": 0, "vyaw": 0, "duration": 1})
        self.assertEqual("error", out["state"])
        self.assertEqual([], worker.calls)



class ReferenceContractTests(unittest.TestCase):
    def test_shared_names_and_supported_actions_exist_in_reference_drivers(self):
        import ast
        root = Path(__file__).resolve().parents[3]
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
        root = Path(__file__).resolve().parents[1]
        config = yaml.safe_load((root/'config.yaml').read_text())
        cards = [p.get_tool() for p in build_plugins(config, 'test', None)]
        names = [c['name'] for c in cards]
        self.assertEqual(len(names), len(set(names)))
        self.assertNotIn('camera_head_depth', names)
        self.assertNotIn('lidar_cloud', names)
        roles = {c['name']: c['type'] for c in cards}
        self.assertEqual('resource', roles['model'])
        self.assertEqual('sensor', roles['loco_state'])
        self.assertEqual('actuator', roles['controlled_spatial'])
        self.assertEqual('actuator', roles['lifting'])



class SkillCancellationTests(unittest.TestCase):
    def test_cancel_before_start_prevents_sdk_execution(self):
        worker, gate = MappingWorker({}), MotionGate()
        notifications = []
        card = BuiltinSkillPlugin({}, worker, 'nav', 'Navigation', gate=gate,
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
)

    def make_card(self, case, replies=None):
        name, skill, resource, _, _ = case
        worker, gate = MappingWorker(replies or {}), MotionGate()
        card = BuiltinSkillPlugin({}, worker, name, skill,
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
        card = BaseDrivePlugin({}, worker, gate, notify)
        out = card.dispatch('move', {'vx': .05, 'vy': 0, 'vyaw': 0,
                                     'duration': -1, 'confirm_motion': True})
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
        card = BaseDrivePlugin({}, worker, gate)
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
        card = BaseDrivePlugin({}, worker, gate)
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        gate.claim('cruzr_nav_owned')
        self.assertEqual({'state': 'idle'}, card.stop())
        self.assertEqual([], worker.calls)
        self.assertEqual('cruzr_nav_owned', gate.owner)

    def test_idle_stop_move_does_not_brake_another_cards_workflow(self):
        for owner in (None, 'cruzr_nav_owned', 'cruzr_localization_owned'):
            with self.subTest(owner=owner):
                worker, gate = MappingWorker({}), MotionGate()
                card = BaseDrivePlugin({}, worker, gate)
                if owner is not None:
                    gate.claim(owner)
                self.assertEqual({'state': 'idle'}, card.dispatch('stop_move', {}))
                self.assertEqual([], worker.calls)
                self.assertEqual(owner, gate.owner)

    def test_stale_active_record_does_not_override_another_cards_ownership(self):
        for action in ('stop', 'stop_move'):
            with self.subTest(action=action):
                worker, gate = MappingWorker({}), MotionGate()
                card = BaseDrivePlugin({}, worker, gate)
                cancelled = threading.Event()
                card._active = ('cruzr_move_already_completed', cancelled)
                gate.claim('cruzr_nav_owned')
                self.assertEqual({'state': 'idle'}, card.dispatch(action, {}))
                self.assertFalse(cancelled.is_set())
                self.assertEqual([], worker.calls)
                self.assertEqual('cruzr_nav_owned', gate.owner)

    def test_stop_move_failure_retains_cancellation_and_ownership(self):
        worker, gate = MappingWorker({'chassis.stop': WorkerError('offline')}), MotionGate()
        card = BaseDrivePlugin({}, worker, gate)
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
                    out = card.start()
                    self.assertEqual('running', out['state'])
                    self.assertEqual('loading', out['data_state'])
                    self.assertEqual('loading', card._state()['state'])
                    self.assertEqual('running', card.start()['state'])
                    card._last_error = 'sensor disconnected'
                    self.assertEqual('error', card._state()['state'])
                    stopped = card.stop()
                    self.assertEqual('idle', stopped['state'])
                    self.assertEqual('error', stopped['data_state'])
                    self.assertEqual('sensor disconnected', stopped['message'])



class JointsDualOutputTests(unittest.TestCase):
    def test_bundled_model_matches_real_joint_names_without_network(self):
        model = ModelPlugin({})
        self.assertIsNotNone(model.urdf)
        self.assertEqual('prismatic', model.joint_types['prismatic_joint'])
        self.assertEqual(19, sum(kind != 'fixed' for kind in model.joint_types.values()))
        self.assertEqual('fixed',model.joint_types['display_head_mount'])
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
        self.assertEqual(.4, raw['L_elbow_roll_joint_position'])
        self.assertEqual(.38, raw['prismatic_joint_position'])
        self.assertEqual(.2, raw['L_elbow_roll_joint_velocity'])
        self.assertIsNone(raw['prismatic_joint_velocity'])
        self.assertEqual(.38, skeleton['joints'][1]['q'])
        model.joint_names = {'wrong_model'}
        card._skeleton_publisher.reset_mock()
        payload = card._read()  # duplicate real source sample is intentionally suppressed
        worker.replies['joints.latest']['header']['stamp']['nanosec'] = 8
        payload = card._read()
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(String=lambda: Obj(data=''))}):
            raw = json.loads(card._make_message(payload).data)
        card._skeleton_publisher.publish.assert_not_called()
        self.assertEqual(.4, raw['L_elbow_roll_joint_position'])
        self.assertEqual(.38, raw['prismatic_joint_position'])


class BaseDriveAngleUnitsTests(unittest.TestCase):
    def test_move_accepts_degrees_converts_once_and_rejects_over_cap(self):
        import math
        worker=MappingWorker({'chassis.status':{'moving':False}})
        done=threading.Event()
        card=BaseDrivePlugin({},worker,MotionGate(),lambda *args:done.set())
        props=card.get_tool()['inputSchema']['properties']
        for name in ('vyaw',):
            self.assertIn('deg/s',props[name]['description'])
            self.assertAlmostEqual(math.degrees(1.),props[name]['maximum'])
        for action,key in (('move','vyaw'),):
            worker.calls.clear()
            result=card.dispatch(action,{'vx':0,'vy':0,key:60,'duration':.1,'confirm_motion':True})
            self.assertEqual('error',result['state'])
            self.assertEqual([],worker.calls)
        out=card.dispatch('move',{'vx':0,'vy':0,'vyaw':-10,'duration':.1,'confirm_motion':True})
        self.assertEqual('moving',out['state']);self.assertTrue(done.wait(2))
        drives=[args for method,args in worker.calls if method=='chassis.drive']
        self.assertTrue(drives)
        for args in drives:self.assertAlmostEqual(math.radians(-10),args['wz'])
