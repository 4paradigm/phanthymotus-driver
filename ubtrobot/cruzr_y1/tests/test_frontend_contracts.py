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
    def test_laser_matches_kuavo_pointcloud_envelope_and_raw_json(self):
        card = LidarSensorPlugin({}, 'test', MappingWorker({}), None)
        outputs = card.get_tool()['topic_out']
        self.assertEqual(['sensor/pointcloud', 'data/json'], [item['format'] for item in outputs])
        self.assertEqual('/test/state/laser_scan/points', outputs[0]['topic'])
        card._publisher = Mock()
        card._json_publisher, card._points_publisher = Mock(), Mock()
        scan = {'frame_id': 'laser', 'angle_min': 0., 'angle_increment': math.pi/2,
                'range_min': .05, 'range_max': 50., 'ranges': [1., 2., None, math.inf, 0.]}
        with patch.dict(sys.modules, {'std_msgs.msg': Obj(Header=Message, String=Message, UInt8MultiArray=Message),
                                     'sensor_msgs.msg': Obj(LaserScan=Message)}):
            # Native LaserScan uses Header.stamp, unlike String messages.
            class Header:
                def __init__(self): self.stamp = Obj(sec=0, nanosec=0)
            with patch.dict(sys.modules, {'std_msgs.msg': Obj(Header=Header, String=Message, UInt8MultiArray=Message)}):
                card._publish(scan)
        raw = json.loads(card._json_publisher.publish.call_args.args[0].data)
        self.assertEqual([1., 2., None, None, None], raw['ranges'])
        self.assertEqual('laser', raw['frame_id'])
        wire = bytes(card._points_publisher.publish.call_args.args[0].data)
        self.assertEqual((16, 2), struct.unpack_from('<II', wire))
        self.assertEqual((1., 0., 0., 0.), struct.unpack_from('<ffff', wire, 8))
        point = struct.unpack_from('<ffff', wire, 24)
        self.assertAlmostEqual(2., point[1])
        self.assertEqual(40, len(wire))
        self.assertEqual(outputs, card._state()['topic_out'])
        self.assertEqual(1, card._publisher.publish.call_count)

    def test_bad_scan_rejected_without_publishing_native_or_preview(self):
        card = LidarSensorPlugin({}, 'test', MappingWorker({}), None)
        for bad in ({}, {'ranges': [1], 'angle_increment': 0}):
            with self.assertRaises(ValueError):
                card.scan_payload(bad)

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

    def test_prismatic_display_has_measured_trunk_without_changing_source_resource(self):
        import xml.etree.ElementTree as ET
        from cards import ModelPlugin
        from device import JointsSensorPlugin
        model=ModelPlugin({});source=Path(model.path).read_text()
        worker=MappingWorker({'joints.latest':{'states':[{'joint_id':'prismatic_joint','position':.38}]}})
        JointsSensorPlugin({},'test',worker,None,model)._read()
        out=model.dispatch('model',{})
        joint=ET.fromstring(out['urdf']).find("joint[@name='prismatic_joint']")
        self.assertEqual('fixed',joint.get('type'))
        self.assertAlmostEqual(1.255,float(joint.find('origin').get('xyz').split()[2]))
        self.assertEqual('prismatic',model.joint_types['prismatic_joint'])
        self.assertEqual(.38,out['prismatic_positions_m']['prismatic_joint'])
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
        self.assertEqual('fixed',joint.get('type'))
        self.assertEqual({},out['prismatic_positions_m'])
        self.assertEqual(['prismatic_joint'],out['prismatic_reference_only'])
        self.assertIsNone(out['snapshot_timestamp_ms'])
