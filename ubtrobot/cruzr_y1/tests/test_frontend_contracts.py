"""Wire formats expected by Agent Core (matching kuavo5-w's preview ports)."""
import json
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from cards import LocoStatePlugin
from device import ImuSensorPlugin, LidarSensorPlugin, build_plugins
from test_adapters import MappingWorker


class Message:
    def __init__(self):
        self.header = Obj(stamp=Obj(sec=0, nanosec=0), frame_id='')
        self.data = None


class FrontendContracts(unittest.TestCase):
    def laser_card(self, **config):
        messages = patch.dict(sys.modules, {
            'std_msgs.msg': Obj(Header=lambda: Obj(stamp=Obj(sec=0, nanosec=0)),
                                String=Message, UInt8MultiArray=Message),
            'sensor_msgs.msg': Obj(LaserScan=Message),
        })
        messages.start()
        self.addCleanup(messages.stop)
        card = LidarSensorPlugin(config, 'test', MappingWorker({}), None)
        card._publisher, card._json_publisher, card._points_publisher = Mock(), Mock(), Mock()
        # Approximate factory base_link <- laser transform observed on Y1.
        mount = {'parent': 'base_link', 'child': 'laser', 'source': '/tf_static',
                 'x': .24392, 'y': -.00658, 'z': 0., 'yaw': -1.55034644762}
        scan = {'frame_id': 'laser', 'angle_min': 0., 'angle_increment': math.pi/2,
                'range_min': .05, 'range_max': 50., 'ranges': [1., .1, None, math.inf, 0.],
                'mount_to_base': mount}
        return card, scan

    def test_laser_matches_kuavo_pointcloud_envelope_and_raw_json(self):
        card, scan = self.laser_card()
        outputs = card.get_tool()['topic_out']
        self.assertEqual(['sensor/pointcloud', 'data/json'], [item['format'] for item in outputs])
        self.assertEqual('/test/state/laser_scan/points', outputs[0]['topic'])
        # Core reads this at startup, before the first scan. Do not transform twice.
        interface = card.dispatch('info', {})['scan_interface']
        self.assertEqual('motus.scan/1', interface['schema'])
        self.assertEqual('base_link', interface['frame_id'])
        self.assertEqual(outputs[0]['topic'], interface['points_topic'])
        self.assertEqual(10., interface['rate_hz'])
        self.assertEqual({'x': 0., 'y': 0., 'yaw': 0., 'source': 'chassis_sdk'},
                         interface['mount_to_base'])
        self.assertNotIn('self_filter_box', interface)
        card._publish(scan)
        native = card._publisher.publish.call_args.args[0]
        self.assertEqual('laser', native.header.frame_id)
        self.assertEqual([1., .1, math.inf, math.inf, 0.], native.ranges)
        self.assertEqual(math.pi/2, native.angle_increment)
        raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
        self.assertEqual([1., .1, None, None, None], raw['ranges'])
        self.assertEqual('laser', raw['frame_id'])
        self.assertEqual(math.pi/2, raw['angle_increment'])
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((16, 2), struct.unpack_from('<II', wire))
        self.assertEqual(40, len(wire))
        # The zero-angle ray looks right. A return only 10 cm ahead of the
        # scanner along +laser_y must still reach Navi in front of the chassis.
        right, front = struct.iter_unpack('<ffff', wire[8:])
        self.assertAlmostEqual(.26436845, right[0], places=6)
        self.assertAlmostEqual(-1.00637091, right[1], places=6)
        self.assertAlmostEqual(.34389909, front[0], places=6)
        self.assertAlmostEqual(-.00453515, front[1], places=6)
        for point in (right, front):
            self.assertEqual((0., 0.), point[2:])
        info = card.dispatch('info', {})
        self.assertEqual(interface, info['scan_interface'])
        self.assertEqual('base_link', info['latest']['points_frame_id'])
        self.assertEqual(scan['mount_to_base'], info['latest']['mount_to_base'])
        self.assertEqual(outputs, card._state()['topic_out'])
        self.assertEqual(1, card._publisher.publish.call_count)

    def test_laser_startup_contract_does_not_substitute_for_factory_data(self):
        card, scan = self.laser_card(hz=8.)
        with patch.object(card, '_ensure_ros'), patch('device.threading.Thread'):
            card.start()
        self.addCleanup(card.stop)
        info = card.dispatch('info', {})
        interface = info['scan_interface']
        self.assertEqual(8., interface['rate_hz'])
        self.assertEqual('loading', info['state'])
        self.assertFalse(info['latest'])
        self.assertEqual(0, info['clouds_published'])
        del scan['mount_to_base']
        card._publish(scan)
        info = card.dispatch('info', {})
        self.assertEqual('lidar_tf_unavailable', info['message'])
        self.assertIsNone(info['latest']['mount_to_base'])
        self.assertIsNone(info['latest']['points_frame_id'])
        card._points_publisher.publish.assert_not_called()

        native = {'parent': 'base_link', 'child': 'base_link', 'source': 'identity',
                  'x': 0., 'y': 0., 'z': 0., 'yaw': 0.}
        card._publish(dict(scan, frame_id='base_link', header={'frame_id': 'base_link'},
                           mount_to_base=native))
        info = card.dispatch('info', {})
        self.assertEqual(interface, info['scan_interface'])
        self.assertEqual(native, info['latest']['mount_to_base'])
        self.assertEqual(1, info['clouds_published'])
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((1., 0., 0., 0.), struct.unpack_from('<ffff', wire, 8))

    def test_laser_invalid_mount_preserves_raw_and_recovers_without_reusing_old_mount(self):
        card, scan = self.laser_card()
        mount = scan['mount_to_base']
        card._publish(scan)
        invalid = (None, dict(mount, child='other'), dict(mount, parent='map'),
                   dict(mount, yaw=math.nan), dict(mount, x=math.inf))
        for bad in invalid:
            with self.subTest(mount=bad):
                sample = dict(scan)
                if bad is None:
                    del sample['mount_to_base']
                else:
                    sample['mount_to_base'] = bad
                card._publish(sample)
                self.assertTrue(card.dispatch('info', {}).get('message'))
                self.assertEqual(1, card._points_publisher.publish.call_count)
        self.assertEqual(1 + len(invalid), card._publisher.publish.call_count)
        self.assertEqual(1 + len(invalid), card._json_publisher.publish.call_count)
        changed = dict(mount, x=.25, y=0., yaw=0., source='/tf')
        card._publish(dict(scan, mount_to_base=changed))
        info = card.dispatch('info', {})
        self.assertEqual(changed, info['latest']['mount_to_base'])
        self.assertEqual(0., info['scan_interface']['mount_to_base']['x'])
        self.assertEqual(2, card._points_publisher.publish.call_count)
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((1.25, 0., 0., 0.), struct.unpack_from('<ffff', wire, 8))
        self.assertFalse(card.dispatch('info', {}).get('message'))

    def test_bad_scan_rejected_without_publishing_native_or_preview(self):
        card = LidarSensorPlugin({}, 'test', MappingWorker({}), None)
        for bad in ({}, {'ranges': [1], 'angle_increment': 0}):
            with self.assertRaises(ValueError):
                card.scan_payload(bad)

    def test_laser_all_invalid_returns_do_not_publish_a_clear_cloud(self):
        card, scan = self.laser_card()
        card._publish(dict(scan, ranges=[None, 0., .049, 51., math.inf]))
        card._points_publisher.publish.assert_not_called()
        self.assertEqual('lidar_no_valid_returns', card.dispatch('info', {})['message'])
        card._publish(scan)
        self.assertEqual(1, card.dispatch('info', {})['clouds_published'])

    def test_loco_display_and_navi_odom_are_distinct(self):
        odom = {'timestamp': 1, 'header': {'frame_id': 'odom'},
                'pose': {'pose': {'position': {'x': 1, 'y': 2},
                                  'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}},
                'twist': {'twist': {'linear': {'x': .2, 'y': .1}, 'angular': {'z': .3}}},
                'localization': {'source_state': 'running', 'header': {'frame_id': 'map'},
                                 'pose': {'position': {'x': 8, 'y': 9},
                                          'orientation': {'x': 0, 'y': 0, 'z': 1, 'w': 0}}}}
        card = LocoStatePlugin({}, 'test', MappingWorker({'chassis.odometry': odom}), None)
        self.assertEqual(['data/json', 'state/odom'], [p['format'] for p in card.get_tool()['topic_out']])
        card._display_publisher = Mock()
        sample = card._read()
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(String=Message)}):
            msg = card._make_message(sample)
        navi = json.loads(msg.data)
        display = json.loads(card._display_publisher.publish.call_args.args[0].data)
        self.assertEqual('motus.odom/1', navi['schema'])
        self.assertEqual([.2, .1, None, None, None, .3], navi['twist'])
        self.assertEqual(1, navi['pose']['pose']['position']['x'])
        self.assertEqual('map', display['frame_id'])
        self.assertEqual('slam', display['pose_source'])
        self.assertEqual(8, display['position_x'])
        self.assertAlmostEqual(math.pi, display['yaw_rad'])
        odom['timestamp'] = 2
        odom['localization'] = {'source_state': 'stale'}
        card._read()
        self.assertEqual('odom', card._display['frame_id'])
        self.assertEqual('odometry', card._display['pose_source'])
        self.assertEqual('stale', card._display['localization_state'])

    def test_external_mode_keeps_all_cards_visible_but_blocks_sdk_calls(self):
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        manifest = yaml.safe_load((Path(__file__).resolve().parents[1] / 'driver.yaml').read_text())
        cards = build_plugins(config, 'test', None)
        self.assertEqual([c['name'] for c in manifest['cards']], [c.get_tool()['name'] for c in cards])
        imu = next(c for c in cards if isinstance(c, ImuSensorPlugin))
        self.assertEqual(30, imu._hz)

    def test_loco_servo_uses_deployed_base_drive_limits_and_hardware_watchdog(self):
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        drive = config['plugins']['base_drive']
        self.assertEqual(100, drive['watchdog_ms'])
        for watchdog in (100, 150):
            # A different valid value catches falling back to the built-in default.
            drive['watchdog_ms'] = watchdog
            cards = build_plugins(config, 'test', None)
            servo = next(card for card in cards if card.get_tool()['name'] == 'loco_servo')
            result = servo.dispatch('config', {'speed_preset': 'custom', 'max_linear_speed_mps': .8,
                                               'max_vy': .8})
            self.assertEqual('idle', result['state'])
            info = servo.dispatch('info', {})
            self.assertEqual(watchdog, info['hardware_watchdog_ms'])
            self.assertEqual(300, info['control_interface']['rate']['watchdog_ms'])
            self.assertEqual([drive['max_linear_speed_mps']]*2,
                             info['control_interface']['limits']['upper'][:2])

    def test_laser_acquisition_recovers_after_reader_startup_race(self):
        import threading
        from device import WorkerError
        class Worker:
            def __init__(self): self.starts = 0
            def call(self, method, **params):
                if method == 'lidar.start':
                    self.starts += 1
                    if self.starts == 1:
                        raise WorkerError('reader_not_ready')
                return {'scan': {'ranges': [1.]}} if method == 'lidar.latest' else {}
        worker = Worker()
        card = LidarSensorPlugin({'hz': 30}, 'test', worker, None)
        done = threading.Event()
        def publish(scan):
            done.set()
        with patch.object(card, '_ensure_ros'), patch.object(card, '_publish', side_effect=publish):
            try:
                card.start()
                self.assertTrue(done.wait(1))
                self.assertEqual(2, worker.starts)
            finally:
                card.stop()

    def test_flat_imu_and_joint_fields_and_chassis_merged_into_loco(self):
        from device import JointsSensorPlugin
        from cards import ModelPlugin
        imu=ImuSensorPlugin({},'test',MappingWorker({'imu.latest':{'measurement':{
            'angular_velocity':{'x':.1,'y':.2,'z':.3},'orientation_covariance':[0.]*9}}}),None)._read()
        self.assertEqual(.1,imu['angular_velocity_x'])
        self.assertEqual([0.]*9,imu['orientation_covariance'])
        self.assertFalse(any(isinstance(v,dict) for v in imu.values()))
        worker=MappingWorker({'chassis.odometry':{},'chassis.status':{'moving':False,'mode':'braked'}})
        loco=LocoStatePlugin({},'test',worker,None);loco._read()
        self.assertFalse(loco._display['chassis_moving'])
        self.assertEqual('braked',loco._display['chassis_mode'])

    def test_prismatic_display_preserves_live_joint_and_source_model(self):
        import xml.etree.ElementTree as ET
        from cards import ModelPlugin
        from device import JointsSensorPlugin
        model=ModelPlugin({});source=Path(model.path).read_text()
        worker=MappingWorker({'joints.latest':{'states':[{'joint_id':'prismatic_joint','position':.38}]}})
        JointsSensorPlugin({},'test',worker,None,model)._read()
        out=model.dispatch('model',{})
        joint=ET.fromstring(out['urdf']).find("joint[@name='prismatic_joint']")
        self.assertEqual('prismatic',joint.get('type'))
        self.assertAlmostEqual(.875,float(joint.find('origin').get('xyz').split()[2]))
        self.assertEqual('prismatic',model.joint_types['prismatic_joint'])
        self.assertEqual(source,out['urdf'])
        self.assertEqual(model.sha256,out['model_sha256'])
        self.assertEqual(source,Path(model.path).read_text())

    def test_all_canvas_parameter_fields_explain_allowed_values(self):
        import yaml
        config=yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        for card in build_plugins(config,'test',None):
            definition=card.get_tool()
            for schema_name in ('inputSchema','configSchema'):
                for name,prop in definition.get(schema_name,{}).get('properties',{}).items():
                    if name=='action':continue
                    self.assertTrue(prop.get('description'),(definition['name'],schema_name,name))

    def test_model_reference_pose_remains_connected_before_first_sample(self):
        import xml.etree.ElementTree as ET
        from cards import ModelPlugin
        model=ModelPlugin({});out=model.dispatch('model',{})
        joint=ET.fromstring(out['urdf']).find("joint[@name='prismatic_joint']")
        self.assertEqual('prismatic',joint.get('type'))
        self.assertEqual(model.urdf,out['urdf'])
        self.assertNotIn('prismatic_positions_m',out)
        self.assertNotIn('snapshot_timestamp_ms',out)
