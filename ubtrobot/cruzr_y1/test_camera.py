"""Multi-instance configuration, physical stream ownership and cleanup."""
import unittest
from unittest.mock import Mock,patch
from camera import CameraCard,SharedStreams
from canvas_lifecycle import CanvasCard


class CameraTests(unittest.TestCase):
    def test_config_is_lazy_and_channels_checked_without_hardware(self):
        worker=Mock();card=CameraCard({},'test',worker,None)
        self.assertTrue(card.get_tool()['multiInstance'])
        self.assertEqual('instance',card.get_tool()['configSchema']['properties']['channel']['scope'])
        out=card.dispatch('config',{'instance_id':'head','device_path':'camera-head-rgbd','channel':'depth'})
        self.assertEqual('idle',out['state'])
        self.assertEqual('image/depth-zlib',out['topic_out'][0]['format'])
        worker.call.assert_not_called()
        self.assertEqual('error',card.dispatch('start',{'instance_id':'bad/name'})['state'])
        self.assertEqual('error',card.dispatch('config',{'instance_id':'front','device_path':'camera-chassis-front-stereo','channel':'depth'})['state'])
        card.dispatch('config',{'instance_id':'one-a'})
        self.assertEqual('error',card.dispatch('config',{'instance_id':'one_a'})['state'])

    def test_same_physical_stream_stops_only_after_last_owner(self):
        worker=Mock();worker.call.return_value={'streams':['color']}
        shared=SharedStreams(worker);cfg={'device_path':'camera-head-rgbd','channel':'rgb'}
        a,b=shared.handle('a',cfg),shared.handle('b',cfg)
        args={'camera_id':'camera-head-rgbd','stream_type':'color'}
        a.call('camera.start',**args);b.call('camera.start',**args)
        self.assertEqual(1,worker.call.call_count)
        a.close();self.assertEqual(1,worker.call.call_count)
        b.close();worker.call.assert_called_with('camera.stop_streams',camera_id='camera-head-rgbd',streams=['color'])
        self.assertFalse(shared.streams)
        with self.assertRaises(RuntimeError):a.call('camera.start',**args)

    def test_canvas_stopping_one_instance_keeps_others_admitted(self):
        original=Mock();original.dispatch.return_value={'state':'running'}
        card=CanvasCard(original);card.dispatch('start',{'instance_id':'a'});card.dispatch('start',{'instance_id':'b'})
        original.dispatch.return_value={'state':'idle'}
        card.dispatch('stop',{'instance_id':'a'});self.assertTrue(card.started)
        self.assertEqual({'b'},card.instances)
        card.dispatch('stop',{'instance_id':'b'});self.assertFalse(card.started)

    def test_reconfigure_replaces_active_node_and_releases_ros_node(self):
        ros=Mock();card=CameraCard({},'test',Mock(),ros)
        def make(*args):
            node=Mock();node._thread=None;node._node=Mock();node._state.return_value={'state':'loading'}
            return node
        with patch('camera.CameraPlugin',side_effect=make),patch('camera.DepthCameraPlugin',side_effect=make):
            out=card.dispatch('start',{'instance_id':'head','channel':'rgb'})
            self.assertEqual('running',out['state']);node=card.nodes['head'][0]
            out=card.dispatch('config',{'instance_id':'head','channel':'depth'})
            self.assertEqual('image/depth-zlib',out['topic_out'][0]['format'])
            node.stop.assert_called_once();node._node.destroy_node.assert_called_once()
            card.dispatch('stop',{'instance_id':'head'});self.assertFalse(card.nodes)

    def test_failed_start_cleans_node_before_lifecycle_rejects_admission(self):
        ros=Mock();card=CameraCard({},'test',Mock(),ros)
        node=Mock();node._thread=None;node._node=Mock();node.start.side_effect=RuntimeError('unavailable')
        with patch('camera.CameraPlugin',return_value=node):
            out=CanvasCard(card).dispatch('start',{'instance_id':'failed'})
        self.assertEqual('error',out['state'])
        self.assertFalse(card.nodes)
        node.stop.assert_called_once();node._node.destroy_node.assert_called_once()

    def test_yuy2_padded_rows_convert_without_numpy(self):
        import subprocess,sys
        script = r"""
import sys
from io import BytesIO
from PIL import Image
from device import CameraPlugin
class NoNumpy:
 def find_spec(self,fullname,path=None,target=None):
  if fullname=='numpy' or fullname.startswith('numpy.'):
   raise ImportError('NumPy deliberately unavailable')
sys.meta_path.insert(0,NoNumpy())
# neutral limited-range black and white; retain row padding handling.
raw=bytes([16,128,235,128,99,99])*4
for encoding in ('YUY2','yuv422_yuy2','yuyv'):
 jpeg=CameraPlugin._jpeg(raw,2,4,6,encoding)
 image=Image.open(BytesIO(jpeg)).convert('RGB')
 assert image.size==(2,4)
 assert max(image.getpixel((0,0)))<15
 assert min(image.getpixel((1,0)))>240
for args in ((b'1234',3,1,6),(b'12',2,1,4)):
 try: CameraPlugin._jpeg(*args,'YUY2')
 except ValueError: pass
 else: raise AssertionError('invalid geometry accepted')
assert 'numpy' not in sys.modules
"""
        result=subprocess.run([sys.executable,'-c',script],capture_output=True,text=True)
        self.assertEqual(0,result.returncode,result.stderr)
