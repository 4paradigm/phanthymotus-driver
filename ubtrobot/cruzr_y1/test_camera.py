"""Multi-instance configuration, physical stream ownership and cleanup."""
import unittest
from unittest.mock import Mock,patch
from camera import CameraCard,StereoCameraCard,SharedStreams
from canvas_lifecycle import CanvasCard


class CameraTests(unittest.TestCase):
    def test_unconfigured_info_preserves_canvas_output_port_without_fake_topic(self):
        for card in (CameraCard({},'test',Mock(),None),
                     StereoCameraCard({},'test',Mock(),None,'left'),
                     StereoCameraCard({},'test',Mock(),None,'right')):
            with self.subTest(card=card.NAME):
                info=card.dispatch('info',{'instance_id':'card-restored'})
                self.assertFalse(info['configured'])
                self.assertEqual(card.get_tool()['topic_out'],info['topic_out'])
                self.assertNotIn('topic',info['topic_out'][0])
                self.assertFalse(card.nodes)
                device=list(card.DEVICES)[-1]
                config=card.dispatch('config',{'instance_id':'card-restored','device_path':device,'channel':'depth'}
                    if card.NAME=='camera' else {'instance_id':'card-restored','device_path':device})
                self.assertEqual('image/depth-zlib',config['topic_out'][0]['format'])
                self.assertTrue(config['topic_out'][0]['topic'].endswith('/depth'))
                self.assertEqual(config['topic_out'],card.dispatch('info',{'instance_id':'card-restored'})['topic_out'])

    def test_duplicate_instances_share_publisher_until_last_owner_stops(self):
        for card in (CameraCard({},'test',Mock(),Mock()),
                     StereoCameraCard({},'test',Mock(),Mock(),'left')):
            device=next(iter(card.DEVICES))
            def make(*args):
                node=Mock();node._thread=None;node._state.return_value={'state':'running'}
                return node
            with patch('camera.CameraPlugin',side_effect=make) as create:
                for ident in ('card-a','card_a','card-third'):
                    result=card.dispatch('start',{'instance_id':ident,'device_path':device})
                    self.assertEqual('running',result['state'])
                    self.assertNotIn('card_',result['topic_out'][0]['topic'])
                self.assertEqual(1,create.call_count)
                original=card.nodes['card-a'][0]
                self.assertIs(original,card.nodes['card_a'][0])
                card.dispatch('stop',{'instance_id':'card-a'})
                original.stop.assert_not_called()
                # Reconfigure a remaining owner; the other keeps the old feed.
                target=list(card.DEVICES)[1]
                card.dispatch('config',{'instance_id':'card_a','device_path':target})
                self.assertEqual(2,create.call_count)
                original.stop.assert_not_called()
                card.dispatch('stop',{'instance_id':'card-third'})
                original.stop.assert_called_once()
                original._node.destroy_node.assert_called_once()
                self.assertEqual('running',card.dispatch('info',{'instance_id':'card_a'})['state'])
                card.dispatch('stop',{})
                self.assertFalse(card.nodes)

    def test_last_owner_stop_failure_retains_node_for_retry(self):
        card=CameraCard({},'test',Mock(),Mock())
        node=Mock();node._thread=None;node._state.return_value={'state':'running'}
        with patch('camera.CameraPlugin',return_value=node):
            for ident in ('a','b'):
                card.dispatch('start',{'instance_id':ident,'device_path':'camera-head-rgbd'})
            card.dispatch('stop',{'instance_id':'a'})
            node.stop.side_effect=RuntimeError('stop_unconfirmed')
            self.assertEqual('error',card.dispatch('stop',{'instance_id':'b'})['state'])
            self.assertIn('b',card.nodes)
            node.stop.side_effect=None
            card.dispatch('stop',{'instance_id':'b'})
            self.assertFalse(card.nodes)

    def test_location_topics_are_ascii_unique_and_match_actual_publisher(self):
        for device,location in (('camera-head-rgbd','head'),('camera-left-arm-rgbd','left_wrist'),
                                ('camera-right-arm-rgbd','right_wrist')):
            card=CameraCard({},'test',Mock(),Mock())
            def make(*args):
                node=Mock();node._state.return_value={'state':'running'}
                node._thread=None
                return node
            with patch('camera.CameraPlugin',side_effect=make):
                topics=[]
                for ident in ('card-first','card-second'):
                    out=card.dispatch('start',{'instance_id':ident,'device_path':device,'channel':'rgb'})
                    topic=out['topic_out'][0]['topic']
                    self.assertEqual('/test/camera/'+location+'/rgb',topic)
                    self.assertTrue(topic.isascii())
                    self.assertEqual(topic,card.nodes[ident][0]._topic)
                    self.assertEqual(topic,card.dispatch('info',{'instance_id':ident})['topic_out'][0]['topic'])
                    topics.append(topic)
                self.assertEqual(*topics)
                moved=card.dispatch('config',{'instance_id':'card-first','device_path':'camera-right-arm-rgbd'})
                self.assertIn('/right_wrist/',moved['topic_out'][0]['topic'])
                self.assertEqual(moved['topic_out'][0]['topic'],card.nodes['card-first'][0]._topic)

    def test_rgb_and_depth_share_canvas_and_tof_fills_width_without_value_changes(self):
        import sys,zlib
        from io import BytesIO
        from types import SimpleNamespace as Obj
        from PIL import Image
        from device import CameraPlugin,DepthCameraPlugin
        class Header:
            def __init__(self):self.stamp=Obj(sec=0,nanosec=0)
        class Message:pass
        for width,height in ((640,360),(240,90)):
            frame={'width':width,'height':height,'step':width*2,'encoding':'16UC1',
                   'data_bytes':b'\xe8\x03'*(width*height),'source_stamp_ns':123,
                   'camera_info_raw':{'width':width,'height':height,'k':[100,0,100,0,100,40,0,0,1]}}
            card=DepthCameraPlugin({},'test',Mock(),None);card._publisher=Mock()
            with patch.dict(sys.modules,{'std_msgs.msg':Obj(Header=Header),'sensor_msgs.msg':Obj(CompressedImage=Message)}):
                card._publish_frame(frame)
            self.assertEqual('',card._last_error)
            pixels=zlib.decompress(card._publisher.publish.call_args.args[0].data)
            image=Image.frombytes('I;16',(640,480),pixels)
            transform=card._metadata['geometry_transform']
            top=60 if width==640 else 120
            self.assertEqual(top,transform['offset_y'])
            self.assertEqual(0,transform['offset_x'])
            self.assertEqual(1000,image.getpixel((0,top)))
            self.assertEqual(1000,image.getpixel((639,479-top)))
            self.assertEqual(0,image.getpixel((0,top-1)))
            self.assertEqual({0,1000},set(image.getdata()))
            self.assertEqual(640/width,transform['scale_x'])
            intrinsics=card._camera_info()[0]['K']
            self.assertAlmostEqual(100*640/width,intrinsics[0])
            self.assertAlmostEqual(40*640/width+top,intrinsics[5])
        jpeg=CameraPlugin._jpeg(bytes([100,130,180])*(640*360),640,360,1920,'rgb8',canvas=(640,480))
        rgb=Image.open(BytesIO(jpeg)).convert('RGB')
        self.assertEqual((640,480),rgb.size)
        self.assertEqual((0,0,0),rgb.getpixel((100,20)))
        self.assertGreater(rgb.getpixel((100,100))[0],90)

    def test_cached_factory_frames_do_not_reserialize_pixels(self):
        from native_backend import NativeBackend
        factory=Mock();factory.read.return_value={'data_bytes':b'pixels','timing':{'source_stamp_ns':123}}
        backend=NativeBackend(Mock(),Mock(),factory)
        args={'camera_id':'camera-head-rgbd','stream_id':'color','after_stamp_ns':123}
        self.assertEqual({'frame_unchanged':True},backend.call('camera.capture_frame',args))
        args['after_stamp_ns']=122
        self.assertEqual(b'pixels',backend.call('camera.capture_frame',args)['data_bytes'])

    def test_side_cards_select_tof_depth_without_stereo_viewpoint(self):
        for side in ('left','right'):
            worker,ros=Mock(),Mock()
            card=StereoCameraCard({},'test',worker,ros,side)
            device='camera-chassis-'+side+'-tof'
            self.assertEqual('error',CameraCard({},'test',worker,ros).dispatch('config',
                {'instance_id':'tof','device_path':device})['state'])
            node=Mock();node._state.return_value={'state':'loading'};node._thread=None
            with patch('camera.DepthCameraPlugin',return_value=node) as constructor, patch('camera.CameraPlugin',return_value=node):
                out=card.dispatch('start',{'instance_id':'tof','device_path':device})
                self.assertEqual('running',out['state'])
                self.assertEqual('depth',out['channel'])
                self.assertIsNone(constructor.call_args.args[0]['viewpoint'])
                self.assertEqual([{'topic':'/test/camera_'+side+'/tof/depth','format':'image/depth-zlib'}],out['topic_out'])
                out=card.dispatch('config',{'instance_id':'tof','device_path':'camera-chassis-front-stereo'})
                self.assertEqual('rgb',out['channel'])
            self.assertNotIn('camera-chassis-'+('right' if side=='left' else 'left')+'-tof',card.DEVICES)

    def test_native_capture_preserves_original_pixels_without_base64(self):
        from native_backend import NativeBackend
        rpc=Mock()
        raw=bytes([100,130,180])*(1280*720)
        rpc.call.return_value={'ok':{'data':raw,'width':1280,'height':720,
            'step':3840,'encoding':'RGB8','timestamp':'1234567','stream_id':'left'}}
        backend=NativeBackend(Mock(),rpc,Mock())
        backend.requested_streams['front']={'left'}
        frame=backend.call('camera.capture_frame',{'camera_id':'front','stream_id':'left'})
        self.assertIs(raw,frame['data_bytes'])
        self.assertNotIn('data_b64',frame)
        self.assertEqual((1280,720),(frame['width'],frame['height']))
        self.assertEqual('RGB8',frame['encoding'])
        self.assertEqual(1234567,frame['source_stamp_ns'])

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
        self.assertEqual('idle',card.dispatch('config',{'instance_id':'one_a'})['state'])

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
            out=card.dispatch('start',{'instance_id':'head','device_path':'camera-head-rgbd','channel':'rgb'})
            self.assertEqual('running',out['state']);node=card.nodes['head'][0]
            out=card.dispatch('config',{'instance_id':'head','channel':'depth'})
            self.assertEqual('image/depth-zlib',out['topic_out'][0]['format'])
            node.stop.assert_called_once();node._node.destroy_node.assert_called_once()
            card.dispatch('stop',{'instance_id':'head'});self.assertFalse(card.nodes)

    def test_failed_start_cleans_node_before_lifecycle_rejects_admission(self):
        ros=Mock();card=CameraCard({},'test',Mock(),ros)
        node=Mock();node._thread=None;node._node=Mock();node.start.side_effect=RuntimeError('unavailable')
        with patch('camera.CameraPlugin',return_value=node):
            out=CanvasCard(card).dispatch('start',{'instance_id':'failed','device_path':'camera-head-rgbd'})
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
 assert len(jpeg)%2==0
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

    def test_slow_encoding_keeps_only_newest_pending_frame_and_stops_both_workers(self):
        import threading,time
        from device import CameraPlugin
        class Worker:
            count=0
            def call(self,method,**args):
                if method=='camera.start':return {'streams':['color']}
                if method=='camera.capture_frame':
                    self.count+=1
                    return {'stream_id':'color','timestamp':self.count}
                return {}
        worker=Worker();card=CameraPlugin({'hz':15},'test',worker,None)
        entered,release,last=threading.Event(),threading.Event(),threading.Event()
        published=[]
        def encode(frame):
            if not published:
                entered.set();release.wait(2)
            published.append(frame['timestamp'])
            if len(published)>=2:last.set()
        with patch.object(card,'_ensure_ros'),patch.object(card,'_publish_frame',side_effect=encode):
            try:
                card.start();self.assertTrue(entered.wait(1))
                deadline=time.monotonic()+2
                while worker.count<4 and time.monotonic()<deadline:time.sleep(.01)
                self.assertGreaterEqual(worker.count,4)
                release.set();self.assertTrue(last.wait(1))
                self.assertEqual(1,published[0]);self.assertGreaterEqual(published[1],3)
                self.assertGreater(card._frames_replaced,0)
            finally:release.set();card.stop()
        self.assertFalse(card._thread.is_alive());self.assertFalse(card._encoder_thread.is_alive())

    def test_rejected_stereo_depth_never_falls_back_to_head_rgb(self):
        worker=Mock();card=StereoCameraCard({},'test',worker,None,'left')
        out=card.dispatch('config',{'instance_id':'front_depth','device_path':'camera-chassis-front-stereo','channel':'depth'})
        self.assertEqual('error',out['state'])
        self.assertIn('stereo_card_only_provides_rgb',out['error'])
        self.assertEqual('error',card.dispatch('start',{'instance_id':'front_depth'})['state'])
        info=card.dispatch('info',{'instance_id':'front_depth'})
        self.assertFalse(info['configured']);self.assertEqual([],info['topic_out'])
        self.assertFalse(card.nodes);worker.call.assert_not_called()
        fixed=card.dispatch('config',{'instance_id':'front_depth','device_path':'camera-chassis-front-stereo','channel':'rgb'})
        self.assertEqual('idle',fixed['state']);self.assertTrue(fixed['configured'])
        self.assertNotIn('front_depth',card.config_errors)
        self.assertEqual('camera-chassis-front-stereo',fixed['device_path'])

    def test_rejected_reconfiguration_blocks_stale_previous_device_on_start(self):
        worker=Mock();card=StereoCameraCard({},'test',worker,None,'left')
        card.dispatch('config',{'instance_id':'front','device_path':'camera-chassis-front-stereo'})
        card.dispatch('config',{'instance_id':'front','device_path':'camera-chassis-front-stereo','channel':'depth'})
        self.assertEqual('error',card.dispatch('start',{'instance_id':'front'})['state'])
        worker.call.assert_not_called()
        self.assertEqual('error',card.dispatch('start',{'instance_id':'unconfigured'})['state'])

    def test_stereo_cards_select_actual_eyes_and_have_distinct_topics(self):
        worker=Mock();worker.call.return_value={'streams':['left']}
        ros=Mock()
        cards=[StereoCameraCard({},'test',worker,ros,side) for side in ('left','right')]
        generic=CameraCard({},'test',worker,ros)
        choices=generic.get_tool()['inputSchema']['properties']['device_path']['enum']
        self.assertNotIn('camera-chassis-front-stereo',choices)
        self.assertNotIn('camera-chassis-rear-stereo',choices)
        selected=[]
        def node(config,*args):
            selected.append(config)
            result=Mock();result._state.return_value={'state':'running'}
            result._thread=None;result._node=Mock()
            return result
        with patch('camera.CameraPlugin',side_effect=node):
            for side,card in zip(('left','right'),cards):
                schema=card.get_tool()
                self.assertEqual('camera_'+side,schema['name'])
                self.assertNotIn('channel',schema['configSchema']['properties'])
                self.assertEqual(['camera-chassis-front-stereo','camera-chassis-rear-stereo','camera-chassis-'+side+'-tof'],
                                 schema['inputSchema']['properties']['device_path']['enum'])
                out=card.dispatch('start',{'instance_id':'front','device_path':'camera-chassis-front-stereo'})
                self.assertEqual('running',out['state'])
                self.assertEqual('/test/camera_'+side+'/front/rgb',out['topic_out'][0]['topic'])
                self.assertEqual(side,selected[-1]['viewpoint'])
                self.assertEqual('camera-chassis-front-stereo',selected[-1]['camera_id'])
                card.dispatch('stop',{'instance_id':'front'})
        worker.call.assert_not_called()

    def test_generic_camera_rejects_stereo_instead_of_retaining_hidden_support(self):
        card=CameraCard({},'test',Mock(),None)
        for camera in ('camera-chassis-front-stereo','camera-chassis-rear-stereo'):
            self.assertEqual('error',card.dispatch('config',{'instance_id':'old','device_path':camera,'channel':'rgb'})['state'])
            self.assertEqual('error',card.dispatch('start',{'instance_id':'old'})['state'])
