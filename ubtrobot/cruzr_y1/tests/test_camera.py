"""Multi-instance configuration, physical stream ownership and cleanup."""
import unittest
from unittest.mock import Mock,patch
from camera import CameraCard,StereoCameraCard,SharedStreams
from canvas_lifecycle import CanvasCard


class CameraTests(unittest.TestCase):
    def test_only_rgbd_card_waits_for_calibration_as_advertised(self):
        from device import CameraPlugin
        rgbd = CameraCard({}, 'test', Mock(), None)
        side = StereoCameraCard({}, 'test', Mock(), None, 'left')
        for card in (rgbd, side):
            self.assertEqual(card is rgbd, '1.5 秒' in card.get_tool()['description'])
            for device in card.DEVICES:
                with self.subTest(device=device):
                    sensor = CameraPlugin({'camera_id': device}, 'test', Mock(), None)
                    with patch.object(sensor._calibration_ready, 'wait') as wait:
                        sensor.wait_for_calibration()
                    if card is rgbd:
                        wait.assert_called_once_with(1.5)
                    else:
                        wait.assert_not_called()

    def test_canvas_stop_while_first_camera_is_waiting_for_intrinsics(self):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        entered, release = threading.Event(), threading.Event()
        original = CameraCard({}, 'test', Mock(), Mock())
        canvas = CanvasCard(original)
        node = Mock()
        node._state.return_value = {'state': 'loading'}
        node._node = None
        node.wait_for_calibration.side_effect = lambda: (entered.set(), release.wait(2))
        with patch('camera.CameraPlugin', return_value=node), ThreadPoolExecutor(2) as pool:
            start = pool.submit(canvas.dispatch, 'start', {'instance_id': 'head',
                                'device_path': 'camera-head-rgbd', 'channel': 'rgb'})
            self.assertTrue(entered.wait(1))
            stop = pool.submit(canvas.stop)
            try:
                self.assertFalse(stop.done())
            finally:
                release.set()
            self.assertEqual('running', start.result(timeout=2)['state'])
            self.assertEqual('idle', stop.result(timeout=2)['state'])
        node.stop.assert_called_once()
        self.assertFalse(original.nodes)
        self.assertFalse(canvas.instances)
        self.assertFalse(canvas.started)

    def test_conflicts_and_changes_after_calibration_do_not_reach_depth_topic(self):
        import sys
        from types import SimpleNamespace as Obj
        from device import DepthCameraPlugin
        sensor = DepthCameraPlugin({}, 'test', Mock(), None)
        sensor._publisher = Mock()
        frame = 'head_front_rgbd_color_frame'
        raw = {'width':640, 'height':360, 'header':{'frame_id':frame},
               'k':[346, 0, 322, 0, 346, 181, 0, 0, 1]}
        def send(n, info, optical=frame):
            sensor._publish_frame({'frame_id': optical, 'width':640, 'height':360,
                                   'source':'factory_rosbridge', 'source_stamp_ns':n,
                                   'camera_info_raw':info})
        with patch.object(sensor, '_encode_frame', return_value=('zlib', b'data', {})), \
             patch.dict(sys.modules, {'std_msgs.msg':Obj(Header=lambda:Obj(stamp=Obj())),
                                     'sensor_msgs.msg':Obj(CompressedImage=lambda:Obj())}):
            send(1, raw, 'other_lens')
            self.assertEqual('camera_info_frame_mismatch', sensor._last_error)
            send(2, dict(raw, width=320))
            self.assertEqual('camera_info_size_mismatch', sensor._last_error)
            sensor._publisher.publish.assert_not_called()
            send(3, raw)
            self.assertTrue(sensor._calibration_ready.is_set())
            send(4, None)
            self.assertEqual('camera_calibration_changed_restart_required', sensor._last_error)
            send(5, dict(raw, k=[350] + raw['k'][1:]))
            self.assertEqual('camera_calibration_changed_restart_required', sensor._last_error)
            sensor._publisher.publish.assert_called_once()
            send(6, raw)
            self.assertEqual(2, sensor._publisher.publish.call_count)
            self.assertFalse(sensor._last_error)

    def test_configured_factory_rgbd_declares_canvas_before_first_frame(self):
        from common.camera_info import for_topic
        card = CameraCard({}, 'test', Mock(), None)
        ids = set()
        for device in card.DEVICES:
            for channel in ('rgb', 'depth'):
                cfg = {'instance_id':'sensor', 'device_path':device, 'channel':channel}
                card.dispatch('config', cfg)
                info = card.dispatch('info', {'instance_id':'sensor'})
                port, = info['topic_out']
                decl = for_topic(info['camera_info'], port['topic'])
                self.assertEqual((640, 480, port['format']), (decl.width, decl.height, decl.format))
                self.assertFalse(decl.known)
                self.assertEqual('unknown', decl.source)
                if channel == 'rgb':
                    ids.add(decl.id)
                else:
                    self.assertIn(decl.id, ids)
                    self.assertEqual('unknown', decl.vendor['registration_to_color'])
        self.assertEqual(len(card.DEVICES), len(ids))
        card.shared.worker.call.assert_not_called()

    def test_start_waits_for_late_factory_info_and_preserves_original_clock(self):
        import sys
        from types import SimpleNamespace as Obj
        from device import CameraPlugin
        from common.camera_info import for_topic
        class Header:
            def __init__(self): self.stamp = Obj(sec=0, nanosec=0)
        class Worker:
            def __init__(self): self.counter = {}
            def call(self, method, **params):
                if method == 'camera.start':
                    return {'streams':[params['stream_type']]}
                if method == 'camera.stop_streams':
                    return {}
                stream = params['stream_id']
                n = self.counter[stream] = self.counter.get(stream, 0) + 1
                frame_id = 'head_front_rgbd_color_frame'
                return {'width':640, 'height':360, 'encoding':'16UC1' if stream == 'depth' else 'YUY2',
                        'step':1280, 'data_bytes':bytes(1280*360), 'source':'factory_rosbridge',
                        'frame_id':frame_id, 'source_stamp_ns':1000+n,
                        'camera_info_raw':None if n == 1 else {
                            'header':{'frame_id':frame_id}, 'width':640, 'height':360,
                            'k':[346,0,322,0,346,181,0,0,1], 'd':[.005,-.04,0,0,.03]}}
        def ros(node): node._publisher = Mock()
        card = CameraCard({'hz':15}, 'test', Worker(), Mock())
        declarations = []
        with patch.object(CameraPlugin, '_ensure_ros', ros), patch.dict(sys.modules, {
            'std_msgs.msg':Obj(Header=Header), 'sensor_msgs.msg':Obj(CompressedImage=type('Message', (), {}))}):
            try:
                for channel in ('rgb', 'depth'):
                    started = card.dispatch('start', {'instance_id':channel, 'channel':channel,
                                                      'device_path':'camera-head-rgbd'})
                    self.assertEqual('running', started['state'])
                    info = card.dispatch('info', {'instance_id':channel})
                    decl = for_topic(info['camera_info'], info['topic_out'][0]['topic'])
                    declarations.append(decl)
                    self.assertEqual((640,480), (decl.width,decl.height))
                    self.assertEqual((346,0,322,0,346,241,0,0,1), decl.K)
                    self.assertEqual('derived-from-K', decl.source)
                    self.assertEqual('source_offset_large', info['metadata']['timing']['clock_status'])
                    self.assertNotIn('clock_reference', decl.vendor)
                    self.assertNotIn('timestamp_source', decl.vendor)
                self.assertEqual(declarations[0].id, declarations[1].id)
                self.assertEqual('registered', declarations[1].vendor['registration_to_color'])
                self.assertFalse(declarations[1].vendor['registered_rgbd_validated'])
            finally:
                card.stop()
        self.assertIsNone(card.dispatch('info', {'instance_id':'depth'})['camera_info'][0]['K'])

    def test_untrusted_raw_camera_info_cannot_claim_registered_geometry(self):
        from device import DepthCameraPlugin
        card = DepthCameraPlugin({}, 'test', Mock(), None)
        frame = 'head_front_rgbd_color_frame'
        raw = {'header':{'frame_id':frame}, 'width':640, 'height':360,
               'k':[346,0,322,0,346,181,0,0,1]}
        for override, problem in [
            ({'height':480}, 'camera_info_size_mismatch'),
            ({'header':{'frame_id':'different_camera'}}, 'camera_info_frame_mismatch'),
            ({'k':[0]*9}, 'invalid_camera_calibration'),
            ({'d':[float('nan')]}, 'invalid_camera_calibration')]:
            card._metadata = {'frame_id':frame, 'source':'factory_rosbridge', 'width':640, 'height':360,
                              'geometry_transform':{'output_width':640, 'output_height':480},
                              'camera_info_raw':{**raw, **override}}
            declaration, = card._camera_info()
            self.assertIsNone(declaration['K'])
            self.assertEqual('unknown', declaration['vendor']['registration_to_color'])
            self.assertEqual(problem, declaration['vendor']['calibration_status'])

    def test_conflicting_factory_optics_block_only_the_affected_depth_pair(self):
        import time
        from factory_ros import FactorySensors, Subscription
        factory = FactorySensors()
        device = 'camera-head-rgbd'
        with patch.object(Subscription, 'start', lambda self:self):
            for stream in ('color', 'depth'):
                factory.start(device, stream)
                reader = factory.readers[device, stream]
                reader.latest, reader.received = {'stream_id':stream}, time.monotonic()
                reader.info = {'header':{'frame_id':'head_front_rgbd_color_frame'},
                               'k':[346,0,322,0,346,181,0,0,1], 'd':[.01,.04]}
        self.assertEqual('depth', factory.read(device, 'depth')['stream_id'])
        reader.info['k'][0] += 5
        with self.assertRaisesRegex(RuntimeError, 'factory_rgbd_calibration_mismatch'):
            factory.read(device, 'depth')
        self.assertEqual('color', factory.read(device, 'color')['stream_id'])

    def test_wrist_preview_can_gain_but_never_silently_lose_calibration(self):
        import json, sys
        from types import SimpleNamespace as Obj
        from device import CameraPlugin, DepthCameraPlugin
        modules = {'std_msgs.msg': Obj(Header=lambda: Obj(stamp=Obj())),
                   'sensor_msgs.msg': Obj(CompressedImage=Obj)}
        for side in ('left', 'right'):
            frame_id = f'wrist_{side}_rgbd_color_frame'
            raw = {'width': 640, 'height': 360, 'header': {'frame_id': frame_id},
                   'k': [346, 0, 322, 0, 346, 181, 0, 0, 1]}
            for cls, encoding in ((CameraPlugin, 'YUY2'), (DepthCameraPlugin, '16UC1')):
                with self.subTest(side=side, encoding=encoding), patch.dict(sys.modules, modules):
                    node = cls({'camera_id': f'camera-{side}-arm-rgbd'}, 'test', Mock(), None)
                    node._running = True
                    node._publisher = Mock()
                    def send(n, info):
                        node._publish_frame(dict(source='factory_rosbridge', frame_id=frame_id,
                            width=640, height=360, step=1280, encoding=encoding, data_bytes=bytes(1280*360),
                            source_stamp_ns=n, camera_info_raw=info))
                        return node._state()

                    for n, (info, reason) in enumerate([
                            (None, 'waiting_for_camera_info'),
                            (['malformed'], 'invalid_camera_calibration'),
                            (dict(raw, height=480), 'camera_info_size_mismatch'),
                            (dict(raw, header={}), 'camera_info_frame_mismatch'),
                            (dict(raw, header={'frame_id':'other'}), 'camera_info_frame_mismatch'),
                            (dict(raw, k=[0]*9), 'invalid_camera_calibration'),
                            (dict(raw, d=[float('nan')]), 'invalid_camera_calibration')], 1):
                        state = send(n, info)
                        self.assertEqual(('running', n, True, reason),
                            (state['state'], state['frames_published'], state['preview_only'], state['message']))
                        decl, = state['camera_info']
                        self.assertEqual((640, 480, None, None, 'unknown'),
                            (decl['width'], decl['height'], decl['K'], decl['D'], decl['source']))
                        self.assertEqual(reason, decl['vendor']['calibration_status'])
                        self.assertNotEqual('registered', decl['vendor'].get('registration_to_color'))
                        self.assertFalse(node._calibration_ready.is_set())
                        json.dumps(state, allow_nan=False)

                    if side == 'right':
                        node.wait_for_calibration(timeout_s=0)
                    good = send(n+1, raw)
                    self.assertTrue(node._calibration_ready.is_set())
                    self.assertNotIn('preview_only', good)
                    self.assertNotIn('message', good)
                    self.assertEqual(side == 'right', good.get('downstream_refresh_required', False))
                    self.assertEqual(241, good['camera_info'][0]['K'][5])
                    for i, info in enumerate((None, dict(raw, height=480), dict(raw, k=[350]+raw['k'][1:])), n+2):
                        bad = send(i, info)
                        self.assertEqual('error', bad['state'])
                        self.assertEqual(good['camera_info'], bad['camera_info'])
                        self.assertEqual(n+1, node._publisher.publish.call_count)
                    self.assertEqual('running', send(i+1, raw)['state'])
                    self.assertEqual(n+2, node._publisher.publish.call_count)

    def test_wrist_rgbd_conflict_only_allows_unnegotiated_depth_preview(self):
        import sys, time
        from types import SimpleNamespace as Obj
        from device import DepthCameraPlugin
        from factory_ros import FactorySensors, Subscription
        factory = FactorySensors()
        self.addCleanup(factory.close)
        device = 'camera-left-arm-rgbd'
        frame_id = 'wrist_left_rgbd_color_frame'
        raw = dict(width=640, height=360, header={'frame_id':frame_id},
                   k=[346, 0, 322, 0, 346, 181, 0, 0, 1])
        node = DepthCameraPlugin({'camera_id':device}, 'test', Mock(), None)
        node._running = True
        node._publisher = Mock()
        with patch.object(Subscription, 'start', lambda self:self), patch.dict(sys.modules, {
                'std_msgs.msg':Obj(Header=lambda:Obj(stamp=Obj())), 'sensor_msgs.msg':Obj(CompressedImage=Obj)}):
            for stream in ('color', 'depth'):
                factory.start(device, stream)
                reader = factory.readers[device, stream]
                reader.latest = dict(source='factory_rosbridge', stream_id=stream, frame_id=frame_id,
                    width=640, height=360, step=1280, encoding='16UC1', data_bytes=bytes(1280*360))
                reader.info, reader.received = raw, time.monotonic()
            conflict = dict(raw, k=[350]+raw['k'][1:])
            reader.info = dict(raw, header='bad')
            self.assertEqual('factory_rgbd_calibration_mismatch', factory.read(device, 'depth')['camera_info_error'])
            for n, info in enumerate((conflict, raw, conflict, raw), 1):
                reader.info = info
                sample = factory.read(device, 'depth')
                node._publish_frame(dict(sample, source_stamp_ns=n))
                state = node._state()
                if n == 1:
                    self.assertTrue(state['preview_only'])
                    self.assertIsNone(state['camera_info'][0]['K'])
                    self.assertEqual('factory_rgbd_calibration_mismatch', state['message'])
                elif n == 3:
                    self.assertEqual('error', state['state'])
                    self.assertEqual(2, node._publisher.publish.call_count)
                else:
                    self.assertEqual('running', state['state'])
                    self.assertEqual('registered', state['camera_info'][0]['vendor']['registration_to_color'])
            self.assertEqual(3, node._publisher.publish.call_count)
            self.assertEqual(raw, factory.read(device, 'color')['camera_info_raw'])

    def test_stale_factory_frame_does_not_refresh_on_decode(self):
        import sys, time
        from device import DepthCameraPlugin
        from factory_ros import image_frame
        from types import SimpleNamespace as Obj
        card = DepthCameraPlugin({}, 'test', Mock(), None)
        card._publisher = Mock()
        sample = image_frame({'header':{'stamp':{'sec':1, 'nanosec':0}}, 'data':'AQI=',
                              'width':1, 'height':1, 'step':2, 'encoding':'16UC1'}, 'depth',
                             receipt_ns=time.time_ns(), receipt_monotonic_s=time.monotonic()-1)
        with patch.dict(sys.modules, {'std_msgs.msg':Obj(Header=lambda:Obj(stamp=Obj())),
                                     'sensor_msgs.msg':Obj(CompressedImage=lambda:Obj())}):
            card._publish_frame(sample)
        self.assertEqual('sensor_receipt_stale_or_future', card._last_error)
        card._publisher.publish.assert_not_called()
        self.assertFalse(card._metadata)

    def test_factory_rgbd_recovers_after_late_frame_without_changing_canvas_calibration(self):
        import sys
        from types import SimpleNamespace as Obj
        from device import CameraPlugin, DepthCameraPlugin
        from telemetry import source_timing

        frame_id = 'head_front_rgbd_color_frame'
        raw = {'width':640, 'height':360, 'header':{'frame_id':frame_id},
               'k':[346, 0, 322, 0, 346, 181, 0, 0, 1]}
        modules = {'std_msgs.msg':Obj(Header=lambda:Obj(stamp=Obj())),
                   'sensor_msgs.msg':Obj(CompressedImage=lambda:Obj())}
        for plugin, encoding in ((CameraPlugin, 'YUY2'), (DepthCameraPlugin, '16UC1')):
            with self.subTest(encoding=encoding), patch.dict(sys.modules, modules), \
                    patch('telemetry.time.monotonic') as clock:
                card = plugin({}, 'test', Mock(), None)
                card._running = True
                card._publisher = Mock()
                frame = {'width':640, 'height':360, 'encoding':encoding, 'step':1280,
                         'data_bytes':bytes(1280*360), 'source':'factory_rosbridge',
                         'frame_id':frame_id, 'camera_info_raw':raw}

                def send(stamp, received, now):
                    clock.return_value = now
                    sample = dict(frame, source_stamp_ns=stamp)
                    sample['timing'] = source_timing(sample, receipt_monotonic_s=received)
                    card._publish_frame(sample)
                    return card._state()

                first = send(1, 10., 10.5)
                self.assertEqual('running', first['state'])
                self.assertEqual(.5, first['max_receipt_age_s'])
                late = send(2, 11., 11.501)
                self.assertEqual('sensor_receipt_stale_or_future', late['message'])
                card._publisher.publish.assert_called_once()
                self.assertEqual(1, late['metadata']['timing']['source_stamp_ns'])
                fresh = send(3, 12., 12.01)
                self.assertEqual('running', fresh['state'])
                self.assertNotIn('message', fresh)
                self.assertEqual(2, card._publisher.publish.call_count)
                self.assertEqual(3, fresh['metadata']['timing']['source_stamp_ns'])
                self.assertEqual(first['camera_info'], fresh['camera_info'])
                info, = fresh['camera_info']
                self.assertEqual('ready', info['vendor']['calibration_status'])
                self.assertEqual((640, 480, 241), (info['width'], info['height'], info['K'][5]))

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
