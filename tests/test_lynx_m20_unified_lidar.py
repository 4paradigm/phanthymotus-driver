import pathlib, sys, unittest, struct, time, types
from types import SimpleNamespace as N
from unittest.mock import Mock, patch
ROOT=pathlib.Path(__file__).resolve().parents[1]
DRIVER=ROOT/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(DRIVER))
from unified_lidar import LidarCard, cloud_sample, build
from optional_stream import imu_sample

def imu():
    v=N(x=1.,y=2.,z=3.,w=4.)
    return N(header=N(frame_id="source",stamp=N(sec=1,nanosec=2)),
        orientation=v,angular_velocity=v,linear_acceleration=v,
        orientation_covariance=[-1.],angular_velocity_covariance=[0.],linear_acceleration_covariance=[0.])

def cloud(endian="<", values=(1.,2.,3.)):
    return N(header=imu().header,fields=[N(name=a,offset=i*4,datatype=7,count=1) for i,a in enumerate("xyz")],
        width=1,height=1,point_step=12,row_step=16,is_bigendian=endian==">",
        data=struct.pack(endian+"fff",*values)+b"PAD!")

class UnifiedTest(unittest.TestCase):
    def setUp(self):
        self.nodes=N(robot=Mock(),core=Mock())
        self.nodes.robot.create_subscription.side_effect=lambda *a:N(topic=a[1],callback=a[2])
        self.nodes.core.create_publisher.side_effect=lambda *a:Mock()
        self.std=types.ModuleType("std_msgs");msg=types.ModuleType("std_msgs.msg")
        msg.String=type("String",(),{"data":""});msg.UInt8MultiArray=type("UInt8MultiArray",(),{"data":b""});self.std.msg=msg
        ros=types.ModuleType("rclpy");q=types.ModuleType("rclpy.qos");q.qos_profile_sensor_data=object();ros.qos=q
        sensor=types.ModuleType("sensor_msgs");sm=types.ModuleType("sensor_msgs.msg");sm.Imu=type("Imu",(),{});sm.PointCloud2=type("PointCloud2",(),{});sensor.msg=sm
        self.mod=patch.dict(sys.modules,{"std_msgs":self.std,"std_msgs.msg":msg,"rclpy":ros,"rclpy.qos":q,"sensor_msgs":sensor,"sensor_msgs.msg":sm})
        self.mod.start();self.addCleanup(self.mod.stop)
    def make(self,**config):
        return build(self.nodes,"host",{"lidar":config,"topics":{}})
    def test_imu_conversion_preserves_source_header(self):
        out=imu_sample(imu())
        self.assertIsNone(out["quat_x"]);self.assertEqual(out["gyro_y"],2.);self.assertEqual(out["frame_id"],"source")
    def test_cloud_layout_and_endian(self):
        for endian in ("<",">"):
            sample,payload=cloud_sample(cloud(endian))
            self.assertEqual(sample["point_count"],1)
            self.assertEqual(struct.unpack("<IIfff",payload),(12,1,-1.,2.,-3.))
    def test_invalid_cloud_not_published(self):
        with self.assertRaises(ValueError):cloud_sample(cloud(values=(float("nan"),2.,3.)))
        m=cloud();m.row_step=1
        with self.assertRaises(ValueError):cloud_sample(m)
    def test_single_card_four_distinct_outputs(self):
        c=self.make(enabled=True)
        t=c.get_tool()
        self.assertEqual(t["name"],"lidar")
        self.assertEqual(len(t["topic_out"]),4)
        self.assertEqual(len({x["topic"] for x in t["topic_out"]}),4)
        self.assertEqual(c.dispatch("info",{})["topic_out"],t["topic_out"])
        self.assertFalse(c.dispatch("info",{})["ready"])
    def test_disabled_no_subscriptions(self):
        c=self.make()
        c.start()
        self.assertEqual(c.dispatch("start",{})["state"],"error")
        self.nodes.robot.create_subscription.assert_not_called()
    def test_imu_only_no_raw_subscriptions_and_stale(self):
        c=self.make(enabled=True)
        result=c.dispatch("start",{})
        self.assertEqual(result["state"],"running")
        self.assertEqual(self.nodes.robot.create_subscription.call_count,2)
        self.assertEqual({a.args[1] for a in self.nodes.robot.create_subscription.call_args_list},{"/LIDAR/IMU201","/LIDAR/IMU202"})
        cb=self.nodes.robot.create_subscription.call_args_list[0].args[2]
        cb(imu());status=c.dispatch("info",{})
        self.assertTrue(status["channels"]["imu201"]["fresh"])
        self.assertFalse(status["channels"]["front"]["fresh"])
        self.assertFalse(status["channels"]["imu202"]["fresh"])
        stream=c.streams["imu201"];sample=stream.samples["201"][1];stream.samples["201"]=(time.monotonic()-10,sample)
        self.assertIsNone(c.dispatch("info",{})["channels"]["imu201"]["sample"])
        c.dispatch("start",{});self.assertEqual(self.nodes.robot.create_subscription.call_count,2)
        c.stop();cb(imu())
        self.assertFalse(c.dispatch("info",{})["ready"])
        self.assertEqual(self.nodes.robot.destroy_subscription.call_count,2)
    def test_raw_enabled_without_fallback(self):
        c=self.make(enabled=True,front=True,rear=True)
        c.dispatch("start",{})
        self.assertEqual({a.args[1] for a in self.nodes.robot.create_subscription.call_args_list},{"/LIDAR/POINTS","/LIDAR/POINTS2","/LIDAR/IMU201","/LIDAR/IMU202"})
        cb=self.nodes.robot.create_subscription.call_args_list[0].args[2];cb(cloud())
        self.assertTrue(c.dispatch("info",{})["channels"]["front"]["fresh"])
        self.assertFalse(c.dispatch("info",{})["channels"]["rear"]["fresh"])
        self.assertEqual(c.streams["front"].pub.publish.call_count,1)
    def test_reject_fused_or_duplicate_input(self):
        for topics in ({"lidar":"/grid_map_3d"},{"lidar_rear":"/LIDAR/POINTS"}):
            with self.assertRaises(ValueError):build(self.nodes,"host",{"topics":topics,"lidar":{"enabled":True}})
    def test_partial_start_rolls_back(self):
        c=self.make(enabled=True)
        self.nodes.robot.create_subscription.side_effect=[object(),RuntimeError("fail")]
        with self.assertRaises(RuntimeError):c.dispatch("start",{})
        self.assertFalse(c.dispatch("info",{})["ready"])
        self.assertFalse(any(s.running for s in c.streams.values()))
        self.nodes.robot.destroy_subscription.assert_called_once()
    def test_registration_single_card(self):
        source=(DRIVER/"device.py").read_text(encoding="utf-8")
        self.assertIn("from unified_lidar import build",source)
        self.assertNotIn('("lidar_rear", PointCloud2',source)
        self.assertNotIn('("lidar", PointCloud2',source)
        manifest=(DRIVER/"driver.yaml").read_text(encoding="utf-8")
        self.assertNotIn("name: lidar_rear,",manifest)
        self.assertNotIn("name: lidar_imu,",manifest)
        self.assertEqual(manifest.count("name: lidar,"),1)
        self.assertIn("unified_lidar.py optional_stream.py",(DRIVER/"Dockerfile").read_text(encoding="utf-8"))
