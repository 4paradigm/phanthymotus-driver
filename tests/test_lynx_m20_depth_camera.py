import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from depth_camera import build
import struct,zlib
from types import SimpleNamespace as N
def test_conversion():
    from depth_camera import convert
    h=N(frame_id="depth",stamp=N(sec=2,nanosec=0))
    row=struct.pack(">HHH",1000,0,2000)+bytes(1274)+b"xx"
    m=N(header=h,encoding="16UC1",width=640,height=480,step=1282,data=row*480,is_bigendian=True)
    out,p=convert(m)
    assert out["valid_pixels"]==960
    assert struct.unpack_from("<HHH",zlib.decompress(p))==(1000,0,2000)

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from depth_camera import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: depth_camera,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('depth_camera.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('depth_camera:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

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
