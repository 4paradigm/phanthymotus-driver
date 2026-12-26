"""Battery telemetry crosses ROS masters without exposing actuator publishers."""
import importlib.util
from pathlib import Path
import queue
import sys
import types
import unittest
from unittest.mock import Mock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

spec=importlib.util.spec_from_file_location('battery_relay_test',Path(__file__).resolve().parents[1]/'host/battery_relay.py')
relay=importlib.util.module_from_spec(spec);spec.loader.exec_module(relay)


class BatteryRelayTests(unittest.TestCase):
    def test_direct_tcpros_socket_uses_scoped_alias(self):
        class Original:
            def connect(self,value):return value
            def connect_ex(self,value):return value
        sock=relay.reader_socket('http://192.168.26.22:11311',Original)()
        self.assertEqual(sock.connect(('m485-73',123)),('192.168.26.22',123))
        self.assertEqual(sock.connect_ex(('other',456)),('other',456))

    def test_only_factory_chassis_alias_is_resolved_inside_reader(self):
        resolve=Mock(return_value='address')
        lookup=relay.reader_resolver('http://192.168.26.22:11311',resolve)
        self.assertEqual(lookup('m485-73',123),'address')
        resolve.assert_called_with('192.168.26.22',123)
        lookup('other-host',456)
        resolve.assert_called_with('other-host',456)

    def test_reader_uses_chassis_master_and_preserves_verified_wire_values(self):
        output=queue.Queue(2);stop=Mock();stop.is_set.side_effect=[False,True]
        expected_type,md5=relay.SCHEMAS['/battery']
        class Battery:
            _md5sum=md5
            def deserialize(self,raw):
                self.percentage=23.;self.voltage=0.;self.current=float('nan');return self
        dynamic=types.SimpleNamespace(generate_dynamic=lambda *a:{expected_type:Battery})
        logsafe=Mock()
        modules={'genpy':types.SimpleNamespace(dynamic=dynamic),'genpy.dynamic':dynamic,'logsafe':logsafe}
        ros=Mock();ros.is_shutdown.return_value=False
        def subscribe(topic,cls,callback,**kw):
            if topic=='/battery':callback(types.SimpleNamespace(_buff=b'raw',_connection_header={
                'type':expected_type,'md5sum':md5,'message_definition':'definition'}))
            return Mock()
        ros.Subscriber.side_effect=subscribe;modules['rospy']=ros
        with patch.dict(sys.modules,modules),patch.dict(relay.os.environ,{'ROS_MASTER_URI':'http://upper:11311'}), \
                patch.object(relay.socket,'getaddrinfo'),patch.object(relay.socket,'gethostbyname'), \
                patch.object(relay.socket,'socket'):
            relay.collect('http://chassis:11311',output,stop)
            logsafe.install.assert_called_once_with(check_fd=False)
            self.assertEqual(relay.os.environ['ROS_MASTER_URI'],'http://chassis:11311')
        sample=output.get_nowait()['/battery']
        self.assertEqual(sample['values']['percentage'],23.)
        self.assertEqual(sample['values']['voltage'],0.)
        self.assertIsNone(sample['values']['current'])
        ros.Publisher.assert_not_called()

    def test_publisher_keeps_upper_master_and_expires_stale_sources(self):
        process=Mock();process.is_alive.side_effect=[True,False]
        output=Mock();output.get.return_value={'/battery':{'received_ms':1,'values':{'percentage':23}}}
        output.get_nowait.side_effect=queue.Empty
        frames=Mock();frames.get_nowait.side_effect=queue.Empty
        context=Mock();context.Queue.side_effect=[output,frames];context.Process.return_value=process
        ros=Mock();ros.is_shutdown.side_effect=[False,True]
        publisher=ros.Publisher.return_value
        logsafe=Mock()
        modules={'rospy':ros,'std_msgs.msg':types.SimpleNamespace(String=lambda **kw:kw),'logsafe':logsafe}
        with patch.dict(sys.modules,modules),patch.object(relay.multiprocessing,'get_context',return_value=context), \
                patch.dict(sys.modules,{'rosgraph':types.SimpleNamespace(Master=lambda n:Mock())}), \
                patch.object(relay,'controller_odom_owner',return_value=False), \
                patch.object(relay,'telemetry_types',return_value={}),patch.object(relay,'TELEMETRY',()), \
                patch.dict(relay.os.environ,{'ROS_MASTER_URI':'http://upper:11311','KUAVO_BATTERY_MASTER':'http://chassis:11311'}), \
                patch.object(relay.time,'time',return_value=10.):
            relay.main()
            logsafe.install.assert_called_once_with(check_fd=False)
            self.assertEqual(relay.os.environ['ROS_MASTER_URI'],'http://upper:11311')
        self.assertEqual(context.Process.call_args.kwargs['args'][0],'http://chassis:11311')
        self.assertEqual(publisher.publish.call_args.args[0],{'data':'{"sources": {}}'})
        self.assertIn(('/motus/kuavo5w/battery',modules['std_msgs.msg'].String),[c.args[:2] for c in ros.Publisher.call_args_list])
        self.assertIn(('/motus/kuavo5w/laser_mount',modules['std_msgs.msg'].String),[c.args[:2] for c in ros.Publisher.call_args_list])
        process.start.assert_called_once();output.close.assert_called_once()

    def test_controller_feedback_requires_exclusive_source_and_fresh_valid_odometry(self):
        self.assertTrue(relay.controller_odom_owner([], '/relay'))
        self.assertTrue(relay.controller_odom_owner([('/odom',['/relay'])],'/relay'))
        self.assertFalse(relay.controller_odom_owner([('/odom',['/factory'])],'/relay'))
        vector=lambda **kw:types.SimpleNamespace(**kw)
        m=vector(header=vector(frame_id='odom',stamp=vector(to_sec=lambda:100.)),child_frame_id='base_link',
            pose=vector(pose=vector(position=vector(x=1.,y=2.,z=0.),orientation=vector(x=0.,y=0.,z=0.,w=1.))),
            twist=vector(twist=vector(linear=vector(x=0.,y=0.),angular=vector(z=0.))))
        self.assertTrue(relay.controller_odom_valid(m,100.1))
        m.child_frame_id='base_footprint'
        self.assertTrue(relay.controller_odom_valid(m,100.1))
        m.child_frame_id='laser';self.assertFalse(relay.controller_odom_valid(m,100.1))
        m.child_frame_id='base_link'
        self.assertFalse(relay.controller_odom_valid(m,101.))
        m.header.frame_id='map';self.assertFalse(relay.controller_odom_valid(m,100.1))
        m.header.frame_id='odom';m.pose.pose.orientation.w=0.
        self.assertFalse(relay.controller_odom_valid(m,100.1))

    def test_sensor_allowlist_contains_no_actuator_or_control_input(self):
        destinations=[s[1] for s in relay.TELEMETRY]
        self.assertFalse(set(destinations)&{'/cmd_vel','/cmd_vel_world','/odom','/imu','/scan','/stop_robot'})
        self.assertEqual(len(destinations),len(set(destinations)))
        self.assertIn('/motus/kuavo5w/chassis/imu',destinations)

    def test_sensor_frames_keep_serialized_stamp_and_are_bounded_and_rate_limited(self):
        spec=relay.TELEMETRY[0];previous={}
        message=types.SimpleNamespace(_connection_header={'callerid':'/free_lidar_node'},
                                      serialize=lambda stream:stream.write(b'original ROS header and ranges'))
        packet=relay.telemetry_frame(spec,message,10.,previous)
        self.assertEqual(packet,('/scan',10.,b'original ROS header and ranges'))
        self.assertIsNone(relay.telemetry_frame(spec,message,10.01,previous))
        message._connection_header={'callerid':'other'}
        self.assertIsNone(relay.telemetry_frame(spec,message,11.,previous))
        message._connection_header={'callerid':'/free_lidar_node'}
        message.serialize=lambda stream:stream.write(b'x'*(spec[5]+1))
        self.assertIsNone(relay.telemetry_frame(spec,message,12.,previous))

    def test_laser_mount_packet_extracts_verified_planar_transform_and_rejects_tilt(self):
        import math
        yaw = 0.017
        pkt = relay.laser_mount_packet(0.255, -0.018, 0.410, 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        self.assertEqual(pkt['schema'], 'motus.scan_mount/1')
        self.assertEqual(pkt['status'], 'available')
        self.assertEqual(pkt['mount_to_base']['source'], 'chassis_sdk')
        self.assertAlmostEqual(pkt['mount_to_base']['x'], 0.255, places=6)
        self.assertAlmostEqual(pkt['mount_to_base']['y'], -0.018, places=6)
        self.assertAlmostEqual(pkt['mount_to_base']['yaw'], yaw, places=6)
        with self.assertRaises(ValueError):
            relay.laser_mount_packet(0.255, -0.018, 0.410, 0.5, 0.0, 0.0, math.sqrt(0.75))
