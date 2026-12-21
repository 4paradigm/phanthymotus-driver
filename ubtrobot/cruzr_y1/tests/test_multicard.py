"""Blocking camera I/O must not serialize independent telemetry streams."""
import asyncio
import threading
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace as Obj
from camera import SharedStreams
from device import LidarSensorPlugin, ImuSensorPlugin
from native_backend import NativeBackend


class MultiCardTests(unittest.TestCase):
    def test_shared_stream_slow_start_does_not_block_another_stream(self):
        entered,release,other_done=threading.Event(),threading.Event(),threading.Event()
        worker=Mock()
        def call(method,**args):
            if args.get('camera_id')=='head':entered.set();release.wait(2)
            else:other_done.set()
            return {'streams':['color']}
        worker.call.side_effect=call
        shared=SharedStreams(worker)
        first=shared.handle('a',{'device_path':'head','channel':'rgb'})
        second=shared.handle('b',{'device_path':'wrist','channel':'rgb'})
        t=threading.Thread(target=lambda:first.call('camera.start',camera_id='head'))
        t.start()
        try:
            self.assertTrue(entered.wait(1))
            second.call('camera.start',camera_id='wrist')
            self.assertTrue(other_done.is_set())
            self.assertTrue(t.is_alive())
        finally:release.set();t.join(2)

    def test_same_stream_start_is_single_and_failed_stop_keeps_ownership_for_retry(self):
        worker=Mock();worker.call.return_value={'streams':['color']}
        shared=SharedStreams(worker);cfg={'device_path':'head','channel':'rgb'}
        first,second=shared.handle('a',cfg),shared.handle('b',cfg)
        self.assertIs(first.lock,second.lock)
        first.call('camera.start');second.call('camera.start')
        self.assertEqual(1,worker.call.call_count)
        first.close()
        worker.call.side_effect=TimeoutError('stop unconfirmed')
        with self.assertRaises(TimeoutError):second.close()
        self.assertEqual({'b'},shared.streams[second.key]['owners'])
        worker.call.side_effect=None;second.close()
        self.assertFalse(shared.streams)
        self.assertIs(second.lock,shared.handle('c',cfg).lock)

    def test_native_camera_slow_start_does_not_block_another_device_capture(self):
        entered,release=threading.Event(),threading.Event()
        rpc=Mock()
        def call(board,service,method,args=None):
            if method=='ListSupportedStreamProfiles':
                entered.set();release.wait(2)
                return {'ok':{'value':[{'stream_id':'right','type':'STREAM_TYPE_COLOR','viewpoint':'VIEWPOINT_RIGHT'}]}}
            if method=='ObserveStatus':return {'current':{'state':'CAMERA_STATE_STREAMING','active_streams':['right']}}
            if method=='ListCalibrations':return {'ok':{'value':[]}}
            if method=='CaptureFrame':return {'ok':{'data':b'pixel','timestamp':'123'}}
            return {}
        rpc.call.side_effect=call
        backend=NativeBackend(Mock(),rpc,Mock())
        backend.requested_streams['rear']={'right'}
        t=threading.Thread(target=lambda:backend.call('camera.start',{'camera_id':'front','viewpoint':'right'}))
        t.start()
        try:
            self.assertTrue(entered.wait(1))
            frame=backend.call('camera.capture_frame',{'camera_id':'rear','stream_id':'right'})
            self.assertEqual(b'pixel',frame['data_bytes'])
            self.assertTrue(t.is_alive())
            self.assertIs(backend._camera_lock('front'),backend._camera_lock('front'))
        finally:release.set();t.join(2)

    def test_joint_snapshot_does_not_wait_for_vendor_thread_pool(self):
        factory=Mock();factory.read.return_value={'states':[{'joint_id':'lift','position':.2}]}
        backend=NativeBackend(Obj(METHODS=(),health=lambda:{}),Mock(),factory)
        with patch('native_backend.asyncio.to_thread',side_effect=AssertionError('pool must not be used')):
            value=asyncio.run(backend.dispatch('joints.latest',{}))
        self.assertEqual(.2,value['states'][0]['position'])
        factory.read.assert_called_once_with()

    def test_lidar_only_converts_new_source_samples_and_retries_failed_publication(self):
        worker=Mock();card=LidarSensorPlugin({},'test',worker,None)
        scan={'header':{'stamp':{'sec':1,'nanosec':0}}}
        reads=0
        def call(method,**args):
            nonlocal reads
            if method=='lidar.start':return {}
            reads+=1
            if reads==4:card._stop_event.set()
            return {'scan':scan,'sequence':7}
        worker.call.side_effect=call
        card._source_started=False;card._source_scan_key=None
        with patch.object(card._stop_event,'wait'),patch.object(card,'_publish',side_effect=[RuntimeError('DDS busy'),None]) as publish:
            card._poll_loop()
        self.assertEqual(2,publish.call_count)
        self.assertEqual(7,card._source_scan_key)

    def test_json_and_lidar_publishers_have_bounded_best_effort_history(self):
        import sys
        def qos(**kwargs):return kwargs
        node=Mock();ros=Obj(ctx_core=object(),executor_core=Mock())
        modules={'rclpy.node':Obj(Node=Mock(return_value=node)),
                 'rclpy.qos':Obj(QoSProfile=qos,ReliabilityPolicy=Obj(BEST_EFFORT='best_effort')),
                 'sensor_msgs.msg':Obj(LaserScan=object),
                 'std_msgs.msg':Obj(String=object,UInt8MultiArray=object)}
        for cls in (ImuSensorPlugin,LidarSensorPlugin):
            node.reset_mock()
            with patch.dict(sys.modules,modules):cls({},'test',Mock(),ros)._ensure_ros()
            for call in node.create_publisher.call_args_list:
                self.assertEqual({'depth':1,'reliability':'best_effort'},call.args[2])

    def test_camera_instance_start_does_not_hold_card_registry_lock(self):
        from camera import CameraCard
        card=CameraCard({},'test',Mock(),Mock())
        entered,release=threading.Event(),threading.Event()
        first=Mock(); second=Mock()
        first._state.return_value={'state':'running'}; second._state.return_value={'state':'running'}
        def slow(): entered.set(); release.wait(2)
        first.start.side_effect=slow; second.start.side_effect=lambda: None
        with patch('camera.CameraPlugin',side_effect=[first,second]):
            t=threading.Thread(target=lambda:card.dispatch('start',{'instance_id':'a','device_path':'camera-head-rgbd','channel':'rgb'}));t.start()
            try:
                self.assertTrue(entered.wait(1))
                card.dispatch('start',{'instance_id':'b','device_path':'camera-right-arm-rgbd','channel':'rgb'})
                second.start.assert_called_once()
            finally:release.set();t.join(2)
