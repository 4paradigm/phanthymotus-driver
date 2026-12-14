import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from mapping_view import build
import struct
from types import SimpleNamespace as N
def test_conversion():
    from mapping_view import convert
    m=N(header=N(frame_id="map",stamp=N(sec=1,nanosec=0)),info=N(width=2,height=1,resolution=.5,origin=N(position=N(x=1,y=2,z=0),orientation=N(x=0,y=0,z=0,w=1))),data=[-1,100])
    out,p=convert(m,{"frame_id":"map","x":2.,"y":3.,"yaw":0.})
    assert out["point_count"]==1 and out["pose_available"]
    assert struct.unpack_from("<I",p,13)[0]==1
    assert struct.unpack_from("<fff",p,17)==(1.75,2.25,0.)

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from mapping_view import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: mapping_view,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('mapping_view.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('mapping_view:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_lifecycle_and_freshness(self):
        import optional_stream as s, types, time
        src=Mock();core=Mock();node=N(robot=src,core=core)
        card=s.StreamCard(node,"test","sample","test",{"enabled":True},[("lane","/sample",object,lambda m:({"v":m},None))])
        std=types.ModuleType("std_msgs");msg=types.ModuleType("std_msgs.msg")
        msg.String=type("String",(),{"data":""});msg.UInt8MultiArray=type("UInt8MultiArray",(),{"data":b""});std.msg=msg
        ros=types.ModuleType("rclpy");q=types.ModuleType("rclpy.qos");q.qos_profile_sensor_data=object();ros.qos=q
        with patch.dict(sys.modules,{"std_msgs":std,"std_msgs.msg":msg,"rclpy":ros,"rclpy.qos":q}):
            self.assertFalse(card.dispatch("info",{})["ready"])
            self.assertEqual(card.dispatch("start",{})["state"],"running")
            cb=src.create_subscription.call_args.args[2]
            cb(3)
            self.assertTrue(card.info()["channels"]["lane"]["fresh"])
            self.assertEqual(card.info()["channels"]["lane"]["sample"],{"v":3})
            self.assertEqual(core.create_publisher.return_value.publish.call_count,1)
            self.assertEqual(card.dispatch("start",{})["state"],"running")
            self.assertEqual(src.create_subscription.call_count,1)
            card.samples["lane"]=(time.monotonic()-10,{"v":3})
            self.assertIsNone(card.info()["channels"]["lane"]["sample"])
            card.stop();cb(4)
            self.assertFalse(card.info()["ready"])
            src.destroy_subscription.assert_called_once()
            self.assertEqual(core.create_publisher.return_value.publish.call_count,1)
    def test_disabled(self):
        import optional_stream as s
        nodes=Mock()
        card=s.StreamCard(nodes,"test","sample","test",{},[])
        card.start()
        self.assertEqual("error",card.dispatch("start",{})["state"])
        nodes.robot.create_subscription.assert_not_called()
