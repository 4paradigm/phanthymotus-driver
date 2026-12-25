"""Two recording SDKs. No live CAN, ROS, motor enable or gripper calls."""
import json
import math
import sys
import time
import unittest
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock, patch

from agilex.piper.device import build_plugins
from agilex.piper.dual_joints import NAMES
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver


class PairTests(unittest.TestCase):
    def setUp(self):
        import yaml
        path = Path(__file__).resolve().parents[1] / 'agilex/piper/config.yaml'
        pair = yaml.safe_load(path.read_text(encoding='utf-8'))['dual_arm']
        self.config = dict(dual_arm=dict(pair, enabled=True, dry_run=False, calibration_verified=True))
        plugins = build_plugins(self.config, 'pair', None)
        self.bundle = DriverBundle(plugins)
        self.left, self.joints, self.servo = plugins[:3]
        self.right = self.servo.arms[1]
        for arm in self.servo.arms:
            arm.driver = IntentDriver(arm.config['can_interface'])
            arm.driver.arm.raw = (1000, 73000, -68000, 4000, 10000, -7000)
            arm.motion_enabled = True
        self.right.driver.arm.raw = (-1000, 73000, -68000, 4000, 10000, -7000)
        self.servo.node = Mock()
        self.servo._subscribe = Mock()
        self.addCleanup(self.servo.dispatch, 'stop', {})

    def begin(self):
        return self.bundle.dispatch('arm_servo', dict(action='start', input_topic='/ik/cmd'))

    def takeover(self, clear=True):
        return self.bundle.dispatch('arm_servo', dict(action='exit_teaching_and_hold', workspace_clear=clear))

    def teaching(self):
        for arm in self.servo.arms:
            arm.driver.arm.mode = 'TEACHING_MODE(0x2)'

    def test_pair_handoff_holds_each_measured_target(self):
        self.teaching()
        initial = [arm.driver.arm.raw for arm in self.servo.arms]
        self.assertEqual(self.takeover()['state'], 'completed')
        self.assertIsNone(self.servo.session)
        for arm, target in zip(self.servo.arms, initial):
            calls = arm.driver.arm.calls
            self.assertIn(('mode', 1, 1, 1, 0), calls)
            self.assertIn(('joints', target), calls)
            self.assertTrue(all(c[1] == target for c in calls if c[0] == 'joints'))
            calls.clear()
        self.assertFalse(self.takeover()['arms']['left']['executed'])
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_pair_handoff_guards(self):
        self.teaching()
        with self.assertRaises(RuntimeError):
            self.takeover(False)
        self.servo.dry_run = True
        with self.assertRaises(RuntimeError):
            self.takeover()
        self.servo.dry_run = False
        self.right.motion_enabled = False
        with self.assertRaises(RuntimeError):
            self.takeover()
        self.right.motion_enabled = True
        self.right.driver.firmware = Mock(return_value='unknown')
        with self.assertRaisesRegex(RuntimeError, 'right'):
            self.takeover()
        for arm in self.servo.arms:
            self.assertFalse(arm.gate.locked())
            self.assertFalse([c for c in arm.driver.arm.calls if c[0] != 'firmware_query'])

    def test_partial_handoff_locks_stream(self):
        self.teaching()
        self.right.driver.arm.MotionCtrl_2 = Mock(side_effect=RuntimeError('lost CAN'))
        with self.assertRaisesRegex(RuntimeError, 'lost CAN'):
            self.takeover()
        self.assertTrue(self.servo.blocked)
        self.assertEqual(list(self.servo.takeover_result), ['left'])
        with self.assertRaises(RuntimeError):
            self.begin()

    def test_cancel_handoff_before_switch(self):
        self.teaching()
        self.right.driver.firmware = Mock(side_effect=lambda **kw: (self.servo.cancel_takeover.set(), 'S-V1.9-0')[1])
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            self.takeover()
        self.assertFalse(self.servo.blocked)
        self.assertFalse(any(c[0]=='mode' for a in self.servo.arms for c in a.driver.arm.calls))

    def frame(self):
        return self.joints.monitor.read()['skeleton']

    def command(self, **changes):
        frame = self.frame()
        q = [j['q'] for j in frame['joints']]
        q[0] += math.radians(.1)
        q[6] -= math.radians(.2)
        data = dict(schema='motus.control/1', dof=12, source='actucore:ik', mode='joint_position',
                    stamp_ms=int(time.time()*1000), seq=1, obs_stamp_ms=frame['timestamp_ms'], ttl_ms=100, values=q)
        data.update(changes)
        return json.dumps(data)

    def test_pair(self):
        self.assertEqual([a.driver.can_name for a in self.servo.arms], ['can_b', 'can_a'])
        self.assertEqual([j['name'] for j in self.frame()['joints']], NAMES)
        display = self.bundle.dispatch('model', {})['urdf']
        for name in NAMES:
            self.assertIn(f'name="{name}"', display)
            self.assertIn(f'name="{name}"', self.servo.xml)
        self.assertIn('<visual', display)
        self.assertNotIn('<visual', self.servo.xml)
        self.assertEqual(self.begin()['control_interface']['joint_names'], NAMES)
        with self.assertRaises(RuntimeError):
            with self.left.operation('arm_control'):
                self.fail()
        generation = self.servo.generation
        self.servo.receive(self.command(), generation)
        self.assertEqual(self.servo.accepted, 1, self.servo.error)
        self.assertEqual([a.driver.arm.raw[0] for a in self.servo.arms], [1100, -1200])
        self.servo.dispatch('pause', {})
        self.assertFalse(any(a.gate.locked() for a in self.servo.arms))
        self.servo.dispatch('resume', {})
        self.servo.receive(self.command(), generation)
        self.assertEqual(self.servo.accepted, 0)

    def test_missing_or_stale(self):
        self.right.driver.arm.frozen = True
        self.assertIsNone(self.frame())
        with self.assertRaises(RuntimeError):
            self.begin()
        self.assertFalse(self.left.gate.locked())
        self.right.driver = None
        self.assertNotIn('control_interface', self.servo.info())

    def test_time_skew(self):
        snapshot = self.right.read_monitor_snapshot()
        snapshot['feedback_time'] -= .08
        with patch.object(self.joints.monitor.right.monitor, '_read_snapshot', return_value=snapshot):
            self.assertIsNone(self.frame())

    def test_jump_and_replay(self):
        self.begin()
        generation = self.servo.generation
        msg = self.command()
        self.servo.receive(msg, generation)
        self.servo.receive(msg, generation)
        self.assertEqual(self.servo.accepted, 1)
        jump = json.loads(self.command(seq=2))
        jump['values'][6] += .1
        self.servo.receive(json.dumps(jump), generation)
        self.assertIn('step', self.servo.error)
        self.assertEqual(self.right.driver.arm.raw[0], -1200)
        self.assertFalse(self.left.gate.locked())

    def test_early_frames_are_paced_without_pausing(self):
        self.begin()
        times = []
        for seq in range(1, 5):
            self.servo.receive(self.command(seq=seq), self.servo.generation)
            times.append(time.monotonic())
            self.assertEqual(self.servo.accepted, seq, self.servo.error)
        self.assertGreaterEqual(times[-1] - times[0], .14)
        self.assertTrue(self.servo.session)

    def test_expired_during_pacing_never_reaches_motors(self):
        self.begin()
        msg = self.command(ttl_ms=20)
        self.servo.next_dispatch = time.monotonic() + .05
        self.servo.receive(msg, self.servo.generation)
        self.assertIn('Expired', self.servo.error)
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_stop_interrupts_pacing_before_write(self):
        self.begin()
        self.servo.stop_stream.set()
        self.servo.receive(self.command(), self.servo.generation)
        self.assertFalse(self.servo.session)
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_ros_wiring(self):
        node = Mock()
        ros = Mock()
        self.servo.ros, self.servo.node = ros, None
        del self.servo._subscribe
        qos = SimpleNamespace(QoSProfile=SimpleNamespace, DurabilityPolicy=Mock(), ReliabilityPolicy=Mock())
        with patch.dict(sys.modules, {'rclpy.node': SimpleNamespace(Node=Mock(return_value=node)),
                                      'rclpy.qos': qos, 'std_msgs.msg': SimpleNamespace(String=SimpleNamespace)}):
            self.servo.start()
            publisher = node.create_publisher
            self.assertEqual(publisher.call_args.args[1], self.servo.urdf_topic)
            self.assertEqual(publisher.call_args.args[2].durability, qos.DurabilityPolicy.TRANSIENT_LOCAL)
            self.assertEqual(publisher.return_value.publish.call_args.args[0].data, self.servo.xml)
            self.assertFalse(self.left.gate.locked())
            self.begin()
            callback = node.create_subscription.call_args.args[2]
            callback(SimpleNamespace(data=self.command()))
            self.assertEqual(self.servo.accepted, 1)
            self.servo.stop()
            node.destroy_subscription.assert_called_once()
            node.destroy_node.assert_called_once()

    def test_invalid_frames(self):
        self.begin()
        for change in [dict(dof=6), dict(obs_stamp_ms=1), dict(stamp_ms=1), dict(values=[99]*12)]:
            self.servo.receive(self.command(**change), self.servo.generation)
            self.assertTrue(self.servo.error)
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_config_and_permission(self):
        for change in [dict(right_can_interface='can_b'), dict(right_xyz_rpy=None),
                       dict(calibration_verified=False)]:
            with self.assertRaises(ValueError):
                build_plugins(dict(self.config, dual_arm=dict(self.config['dual_arm'], **change)), 'pair', None)
        self.right.motion_enabled = False
        with self.assertRaises(RuntimeError):
            self.begin()
        self.assertFalse(any(a.gate.locked() for a in self.servo.arms))

    def test_dry_run(self):
        self.servo.dry_run = True
        self.begin()
        self.servo.receive(self.command(), self.servo.generation)
        self.assertEqual(self.servo.accepted, 1, self.servo.error)
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_teaching_feedback_is_dry_run_only(self):
        self.right.driver.arm.mode = 'TEACHING_MODE(0x2)'
        with self.assertRaisesRegex(RuntimeError, 'unsupported mode'):
            self.begin()
        self.servo.dry_run = True
        self.right.driver.arm.teach = 'START_RECORDING(0x1)'
        with self.assertRaisesRegex(RuntimeError, 'Teaching or trajectory'):
            self.begin()
        self.right.driver.arm.teach = 'DISABLED(0x0)'
        self.begin()
        self.servo.receive(self.command(), self.servo.generation)
        self.assertEqual(self.servo.accepted, 1, self.servo.error)
        self.servo.dispatch('stop', {})
        self.assertFalse(any(a.driver.arm.calls for a in self.servo.arms))

    def test_watchdog(self):
        self.begin()
        self.servo.receive(self.command(), self.servo.generation)
        sink = self.servo.sink
        with patch.object(sink, '_clock', return_value=sink._clock()+300):
            self.servo.tick()
        for arm in self.servo.arms:
            self.assertEqual(sum(c[0] == 'joints' for c in arm.driver.arm.calls), 2)

    def test_partial_failure_latches(self):
        self.begin()
        self.right.driver.arm.JointCtrl = Mock(side_effect=RuntimeError('CAN unavailable'))
        self.servo.receive(self.command(), self.servo.generation)
        self.assertTrue(self.servo.blocked)
        self.assertEqual(sum(c[0] == 'joints' for c in self.left.driver.arm.calls), 2)
        with self.assertRaises(RuntimeError):
            self.begin()

    def test_actucore_ik(self):
        try:
            from plugins.ik import IKPlugin
        except ModuleNotFoundError as exc:
            if exc.name not in ('plugins', 'plugins.ik'):
                raise
            self.skipTest('Set PYTHONPATH to phanthymotus/actucore for the IK integration test')
        card = IKPlugin({}, executor=None)
        # Set equal joint angles before the servo samples its starting position.
        self.right.driver.arm.raw = self.left.driver.arm.raw
        desc = self.begin()['control_interface']
        with patch.object(card, '_fetch_urdf_from_topic', return_value=self.servo.xml) as fetch:
            start = card.dispatch('ik', dict(action='start', control_interface=desc))
            self.assertEqual(start.get('state'), 'running', start)
            self.assertEqual(start['arms']['arm_l']['tip_link'], 'left_tcp')
            self.assertEqual(start['arms']['arm_r']['tip_link'], 'right_tcp')
            fetch.assert_called_once_with(desc['urdf_topic'])
        def refresh():
            card._on_json_input(SimpleNamespace(data=json.dumps(self.frame())))
        refresh()
        poses = card.dispatch('ik', dict(action='get_pose'))['arms']
        self.assertEqual(set(poses), {'arm_l', 'arm_r'})
        left, right = (poses[name]['pose'] for name in ('arm_l', 'arm_r'))
        for a, b, offset in zip(left, right, [0, -.740, 0, 0, 0, 0, 0], strict=True):
            self.assertAlmostEqual(b - a, offset, places=6)
        for name in poses:
            target = list(poses[name]['pose'][:3])
            target[0] += .005
            result = card.dispatch('ik', dict(action='move_to', arm=name, pose=target))
            self.assertTrue(result['ok'], result)
        refresh()
        first = [a.driver.arm.raw for a in self.servo.arms]
        for _ in range(100):
            command = card.next_command()
            if command is None:
                break
            self.servo.receive(json.dumps(command), self.servo.generation)
            self.assertFalse(self.servo.error, self.servo.error)
            time.sleep(.05)
            refresh()
        self.assertGreater(self.servo.accepted, 0)
        for old, arm in zip(first, self.servo.arms):
            self.assertNotEqual(old, arm.driver.arm.raw)
