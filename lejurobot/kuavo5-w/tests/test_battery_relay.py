"""Battery telemetry crosses ROS masters without exposing actuator publishers."""
import importlib.util
from pathlib import Path
import queue
import sys
import types
import unittest
from unittest.mock import Mock,patch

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
        modules={'genpy':types.SimpleNamespace(dynamic=dynamic),'genpy.dynamic':dynamic}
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
            self.assertEqual(relay.os.environ['ROS_MASTER_URI'],'http://chassis:11311')
        sample=output.get_nowait()['/battery']
        self.assertEqual(sample['values']['percentage'],23.)
        self.assertEqual(sample['values']['voltage'],0.)
        self.assertIsNone(sample['values']['current'])
        ros.Publisher.assert_not_called()

    def test_publisher_keeps_upper_master_and_expires_stale_sources(self):
        process=Mock();process.is_alive.side_effect=[True,False]
        output=Mock();output.get.return_value={'/battery':{'received_ms':1,'values':{'percentage':23}}}
        context=Mock();context.Queue.return_value=output;context.Process.return_value=process
        ros=Mock();ros.is_shutdown.side_effect=[False,True]
        publisher=ros.Publisher.return_value
        modules={'rospy':ros,'std_msgs.msg':types.SimpleNamespace(String=lambda **kw:kw)}
        with patch.dict(sys.modules,modules),patch.object(relay.multiprocessing,'get_context',return_value=context), \
                patch.dict(relay.os.environ,{'ROS_MASTER_URI':'http://upper:11311','KUAVO_BATTERY_MASTER':'http://chassis:11311'}), \
                patch.object(relay.time,'time',return_value=10.):
            relay.main()
            self.assertEqual(relay.os.environ['ROS_MASTER_URI'],'http://upper:11311')
        self.assertEqual(context.Process.call_args.kwargs['args'][0],'http://chassis:11311')
        self.assertEqual(publisher.publish.call_args.args[0],{'data':'{"sources": {}}'})
        self.assertEqual(ros.Publisher.call_args.args[:2],('/motus/kuavo5w/battery',modules['std_msgs.msg'].String))
        process.start.assert_called_once();output.close.assert_called_once()
