from types import SimpleNamespace as NS
import unittest

import numpy as np

from deep_robotics.lynx_m20.scan_deskew import correct, decode

CFG = dict(field="time", unit="ms", mode="relative", frame="laser",
           xyz=[0.5, 0, 0], xyzw=[0, 0, 0, 1])


def cloud(points, times):
    data = np.column_stack([points, times]).astype(">f4")
    fields = [NS(name=n, offset=i*4, datatype=7, count=1)
              for i, n in enumerate(["x", "y", "z", "time"])]
    return NS(header=NS(stamp=NS(sec=1, nanosec=0), frame_id="laser"),
              width=len(times), height=1, fields=fields, is_bigendian=True,
              point_step=16, row_step=data.nbytes+4, data=data.tobytes()+bytes(4))


class DeskewTests(unittest.TestCase):
    def test_turning_wall(self):
        t = np.linspace(0, 1, 101)
        angle = t * 0.4
        y = np.sin(t*12)
        x = 5 - t
        raw = np.column_stack([x*np.cos(angle)+y*np.sin(angle)-0.5,
                               y*np.cos(angle)-x*np.sin(angle), t*0])
        scan = decode(cloud(raw, t*100), CFG)
        odom = [(1., [0, 0, 0]), (1.1, [1, 0, 0])]
        imu = [(1., [0, 0, 0, 1]), (1.1, [0, 0, np.sin(.2), np.cos(.2)])]
        result, end, coverage = correct([scan, scan], odom, imu)
        self.assertAlmostEqual(end, 1.1)
        self.assertEqual(coverage, 1)
        self.assertEqual(len(result), 202)
        distance = result[:, 0]*np.cos(.4) - result[:, 1]*np.sin(.4)
        np.testing.assert_allclose(distance, 4, atol=1e-5)
        def line_rms(points):
            xy = points[:, :2]
            return np.linalg.svd(xy-xy.mean(axis=0), compute_uv=False)[-1] / np.sqrt(len(xy))

        self.assertGreater(line_rms(raw), .01)
        self.assertLess(line_rms(result), 1e-5)

    def test_absolute_time_row_padding_and_staggered_scans(self):
        msg = cloud(np.ones((4, 3)), [0, 10, 20, 30])
        msg.width, msg.height, msg.row_step = 2, 2, 36
        msg.data = msg.data[:32] + bytes(4) + msg.data[32:]
        front = decode(msg, CFG)
        np.testing.assert_allclose(front[1], [1, 1.01, 1.02, 1.03])
        rear = decode(cloud(np.ones((2, 3)), [1020, 1040]), dict(CFG, mode="absolute"))
        odom = [(1., [0, 0, 0]), (1.05, [.05, 0, 0])]
        imu = [(s, [0, 0, 0, 1]) for s in (1., 1.05)]
        out, end, _ = correct([front, rear], odom, imu)
        self.assertAlmostEqual(end, 1.04)
        np.testing.assert_allclose(out[:, 0], [1.46, 1.47, 1.48, 1.49, 1.48, 1.5])
        with self.assertRaises(ValueError):
            correct([front, rear], [], imu)
        with self.assertRaises(ValueError):
            correct([front, rear], odom, [(s, [0]*4) for s in (1., 1.05)])
        with self.assertRaises(ValueError):
            correct([front, (rear[0], rear[1]+.1, 2)], odom, imu)

    def test_static_and_invalid(self):
        scan = decode(cloud([[1, 2, 3], [0, 0, 0], [2, 3, 4]], [0, 20, 50]), CFG)
        odom = [(s, [1, 1, 1]) for s in (1., 1.05)]
        imu = [(s, [0, 0, 0, 1]) for s in (1., 1.05)]
        out, _, ratio = correct([scan, scan], odom, imu)
        np.testing.assert_allclose(out[:2], [[1.5, 2, 3], [2.5, 3, 4]])
        self.assertAlmostEqual(ratio, 2/3)
        for poses in ([], imu[:1], [imu[0], (1.5, imu[1][1])]):
            with self.assertRaises(ValueError):
                correct([scan, scan], odom, poses)

    def test_missing_or_fake_time(self):
        for times in ([0, 0], [0, np.nan], [0, 210]):
            with self.assertRaises(ValueError):
                decode(cloud(np.ones((2, 3)), times), CFG)
        msg = cloud(np.ones((2, 3)), [0, 50])
        msg.fields.pop()
        with self.assertRaises(ValueError):
            decode(msg, CFG)

class PluginTests(unittest.TestCase):
    def test_pipeline(self):
        from deep_robotics.lynx_m20.scan_deskew_plugin import ScanDeskew
        packets = []
        nodes = NS(robot=None)
        config = dict(raw_confirmed=True, front=CFG, rear=dict(CFG, xyz=[-.5, 0, 0]),
                      imu_frame="base", body_frame="base", world_frame="odom")
        plugin = ScanDeskew(nodes, {"scan_deskew": config}, "")
        plugin.publisher = NS(publish=packets.append)
        plugin.message = NS
        plugin.dispatch("start", {})
        msg = cloud([[1, 0, 0], [2, 0, 0]], [0, 50])
        plugin.receive("front", msg)
        plugin.receive("rear", msg)
        self.assertFalse(packets)
        for ns in (0, 50000000):
            header = NS(stamp=NS(sec=1, nanosec=ns), frame_id="base")
            plugin.receive("imu", NS(header=header, orientation_covariance=[0],
                                     orientation=NS(x=0, y=0, z=0, w=1)))
            plugin.receive("odometry", NS(header=NS(stamp=header.stamp, frame_id="odom"),
                                          child_frame_id="base",
                                          pose=NS(pose=NS(position=NS(x=0, y=0, z=0)))))
        self.assertEqual(plugin.dispatch("status", {})["published"], 1)
        np.testing.assert_allclose(np.frombuffer(packets[0].data, "<f4", offset=8)[::3],
                                   [1.5, 2.5, .5, 1.5])
        plugin.dispatch("stop", {})
        for side in ("front", "rear"):
            plugin.receive(side, msg)
        self.assertEqual(len(packets), 1)
        config["raw_confirmed"] = False
        self.assertEqual(plugin.dispatch("start", {})["state"], "blocked")

    def test_ros_worker_and_cleanup(self):
        import sys
        import threading
        from unittest.mock import Mock, patch
        from deep_robotics.lynx_m20.scan_deskew_plugin import ScanDeskew
        nodes = Mock()
        ready = threading.Event()
        nodes.core.create_publisher.return_value.publish.side_effect = lambda _: ready.set()
        modules = {"nav_msgs.msg": NS(Odometry=object),
                   "sensor_msgs.msg": NS(Imu=object, PointCloud2=NS),
                   "std_msgs.msg": NS(UInt8MultiArray=NS),
                   "rclpy.qos": NS(QoSProfile=NS, ReliabilityPolicy=NS(BEST_EFFORT=1))}
        cfg = dict(raw_confirmed=True, front=CFG, rear=CFG,
                   imu_frame="base", body_frame="base", world_frame="odom")
        card = ScanDeskew(nodes, {"scan_deskew": cfg}, "robot")
        with patch.dict(sys.modules, modules):
            card.prepare_publisher()
            card.start()
        try:
            self.assertEqual(card.get_tool()["name"], "scan_deskew")
            card.dispatch("start", {})
            callbacks = {c.args[1]: c.args[2] for c in nodes.robot.create_subscription.call_args_list}
            for ns in (0, 50000000):
                stamp = NS(sec=1, nanosec=ns)
                callbacks["/IMU"](NS(header=NS(stamp=stamp, frame_id="base"),
                                     orientation_covariance=[0], orientation=NS(x=0, y=0, z=0, w=1)))
                callbacks["/ODOM"](NS(header=NS(stamp=stamp, frame_id="odom"),
                                      child_frame_id="base", pose=NS(pose=NS(position=NS(x=0, y=0, z=0)))))
            for topic in ("/LIDAR/POINTS", "/LIDAR/POINTS2"):
                callbacks[topic](cloud(np.ones((2, 3)), [0, 50]))
            self.assertTrue(ready.wait(2), card.dispatch("status", {}))
        finally:
            card.stop()
        self.assertEqual(nodes.robot.destroy_subscription.call_count, 4)
