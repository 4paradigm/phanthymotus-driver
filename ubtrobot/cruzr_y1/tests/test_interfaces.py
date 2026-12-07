"""Reference-compatible public controls, transport bounds, and ACP TLS policy."""
import json
import math
import os
import ssl
import struct
import threading
import time
import unittest
from unittest.mock import Mock,patch
from cards import BaseDrivePlugin,FactoryMotionPlugin,MotionGate
from controlled_spatial import ControlledSpatial
from lift import LiftPlugin
from device import _acp_notify
from test_adapters import MappingWorker


class PublicInterfaces(unittest.TestCase):
    def test_base_matches_kuavo_actions_and_continuous_motion_is_cancelled(self):
        worker=MappingWorker({'chassis.status':{'moving':False}})
        completed=threading.Event()
        card=BaseDrivePlugin({},worker,MotionGate(),lambda *args:completed.set())
        schema=card.get_tool()['inputSchema'];actions=schema['x-action-params']
        self.assertEqual(['vx','vy','vyaw','duration','confirm_motion'],actions['move']['params'])
        self.assertEqual(['x','y','yaw','speed','confirm_motion'],actions['move_relative']['params'])
        self.assertIn('confirm_motion',schema['properties'])
        for duration in (0,.05,11):
            self.assertEqual('error',card.dispatch('move',{'confirm_motion':True,'duration':duration})['state'])
        self.assertEqual('error',card.dispatch('move',{'confirm_motion':True,'vx':.7,'vy':.7,'duration':1})['state'])
        self.assertEqual('moving',card.dispatch('move',{'confirm_motion':True,'vyaw':10,'duration':-1})['state'])
        try:
            deadline=time.monotonic()+1
            while not worker.calls and time.monotonic()<deadline:time.sleep(.01)
            drives=[v for k,v in worker.calls if k=='chassis.drive']
            self.assertTrue(drives);self.assertAlmostEqual(math.radians(10),drives[0]['wz'])
        finally:card.dispatch('stop_move',{})
        self.assertTrue(completed.wait(1))

    def test_relative_target_is_body_frame_and_does_not_execute_at_admission(self):
        pose={'header':{'frame_id':'odom'},'pose':{'pose':{'position':{'x':2,'y':3},
             'orientation':{'x':0,'y':0,'z':math.sin(math.pi/4),'w':math.cos(math.pi/4)}}}}
        worker=MappingWorker({'chassis.odometry':pose})
        card=BaseDrivePlugin({},worker,MotionGate())
        with patch('cards.threading.Thread') as thread:
            out=card.dispatch('move_relative',{'confirm_motion':True,'x':1,'y':0,'yaw':90})
        self.assertEqual('moving',out['state'])
        target=thread.call_args.kwargs['args'][2]
        self.assertAlmostEqual(2,target[0]);self.assertAlmostEqual(4,target[1]);self.assertAlmostEqual(math.pi,target[2])
        self.assertFalse(any(k=='chassis.drive' for k,v in worker.calls))

    def test_arm_choices_hide_identifiers_and_reject_arbitrary_commands(self):
        card=FactoryMotionPlugin({},Mock(),MotionGate())
        definition=card.get_tool();props=definition['inputSchema']['properties']
        self.assertEqual('arm_gesture',definition['name'])
        self.assertNotIn('vendor_action_id',props)
        self.assertIn('greetings',props['posture_preset']['enum'])
        with self.assertRaises(ValueError):card._instruction({'gesture':'arbitrary_shell'})
        self.assertEqual('avatar/greetings',card._instruction({'preset_id':'greetings'})['actionId'])

    def test_lifting_matches_panther_position_contract_and_limits(self):
        worker=Mock();card=LiftPlugin({},worker,MotionGate())
        definition=card.get_tool();self.assertEqual('lifting',definition['name'])
        actions=definition['inputSchema']['x-action-params']
        self.assertEqual(['position_m','confirm_motion'],actions['set_position']['params'])
        self.assertEqual(['confirm_motion'],actions['home']['params'])
        self.assertIn('设置0以下请让双臂抬起',definition['description'])
        self.assertIn('设置0以下请让双臂抬起',definition['inputSchema']['properties']['position_m']['description'])
        self.assertEqual('error',card.dispatch('set_position',{'confirm_motion':True,'position_m':.42})['state'])
        worker.call.assert_not_called()
        with patch('lift.threading.Thread') as thread:
            self.assertEqual('moving',card.dispatch('set_position',{'confirm_motion':True,'position_m':.2})['state'])
        self.assertEqual(.2,thread.call_args.kwargs['args'][1])

    def test_spatial_names_speed_ratio_and_password_match_shared_reference(self):
        worker=Mock();card=ControlledSpatial({'max_speed_mps':.5},worker,MotionGate())
        schema=card.get_tool()['inputSchema'];actions=schema['x-action-params']
        self.assertEqual(['map_name'],actions['load_map']['params'])
        self.assertEqual(['name','description'],actions['tag_place']['params'])
        self.assertEqual(['confirm_motion'],actions['stop_mapping']['params'])
        self.assertNotIn('confirm',schema['properties']);self.assertNotIn('map_uuid',schema['properties'])
        self.assertEqual('error',card.dispatch('start_mapping',{'confirm_motion':True,'map_name':'new'})['state'])
        worker.call.assert_not_called()
        worker.call.return_value={'state':'loading'}
        card.dispatch('load_map',{'map_name':'office'})
        worker.call.assert_called_with('spatial.load_map',map_name='office',confirm=True)

    def test_acp_remote_tls_verifies_hostname_certificate_and_blocks_redirect(self):
        with patch.dict(os.environ,{'AGENT_CORE_URL':'https://core.example.test','AGENT_CORE_CA_FILE':''}), \
             patch('device.build_opener') as build:
            _acp_notify('id','completed',{},'base_drive')
        https=build.call_args.args[0]
        self.assertTrue(https._context.check_hostname)
        self.assertEqual(ssl.CERT_REQUIRED,https._context.verify_mode)
        redirect=build.call_args.args[1]
        with self.assertRaises(ValueError):redirect.redirect_request(None,None,302,'',{},'http://evil.test')
        with patch.dict(os.environ,{'AGENT_CORE_URL':'http://core.example.test'}),patch('device.build_opener') as build:
            with self.assertRaises(ValueError):_acp_notify('id','completed',{},'base_drive')
            build.assert_not_called()

    def test_audio_writer_preserves_pcm_and_supplies_silence_without_input(self):
        from test_interaction import worker
        playback=worker.PcmPlayback();playback.last=time.monotonic();playback._remote_stop=Mock();playback._restore_route=Mock()
        playback.process=None
        raw=struct.pack('<1600h',*([1234,-2345]*800));playback.buffer.put_nowait(raw)
        blocks=[]
        def write(data):
            blocks.append(bytes(data))
            if len(blocks)==7:playback.event.set()
            return True
        playback._write=write;playback._run()
        self.assertEqual(44,len(blocks[0]))
        stereo=b''.join(blocks[1:6])
        expected=b''.join(raw[i:i+2]*2 for i in range(0,len(raw),2))
        self.assertEqual(expected,stereo)
        self.assertEqual(bytes(1280),blocks[6])

    def test_rosbridge_throttles_images_at_source_without_reducing_joint_feed(self):
        from factory_ros import FactorySensors,Subscription
        with patch('factory_ros.Subscription.start',lambda self:self):
            factory=FactorySensors()
            factory.start('camera-head-rgbd','color');factory.start()
        self.assertEqual(167,factory.readers[('camera-head-rgbd','color')].throttle_ms)
        self.assertEqual(100,factory.readers[('joints','')].throttle_ms)
        reader=factory.readers[('camera-head-rgbd','color')]
        reader.latest={'timing':{'source_stamp_ns':1}};reader.received=time.monotonic()
        out=reader.snapshot()
        self.assertEqual(1,out['transport']['raw_queue_length'])
        self.assertLess(out['transport']['receive_age_s'],.1)

    def test_arm_public_interface_is_entirely_english(self):
        import json,re
        from cards import FactoryMotionPlugin
        definition=FactoryMotionPlugin({},None,None).get_tool()
        self.assertIsNone(re.search(r'[\u4e00-\u9fff]',json.dumps(definition,ensure_ascii=False)))

    def test_arm_presets_include_preparation_without_separate_card_or_list(self):
        worker=Mock();arm=FactoryMotionPlugin({},worker,MotionGate())
        definition=arm.get_tool()
        self.assertNotIn('list',definition['inputSchema']['properties']['action']['enum'])
        self.assertEqual('error',arm.dispatch('list',{})['state'])
        labels={item['const']:item['title'] for item in definition['inputSchema']['properties']['posture_preset']['oneOf']}
        self.assertEqual('Arms horizontal',labels['avatar_home'])
        self.assertIn('clamp_avatar_ready_short_side',labels)
        self.assertIn('clamp_avatar_ready_long_side',labels)
        self.assertEqual('avatar/clamp_avatar_ready_short_side',arm._instruction({'preset_id':'clamp_avatar_ready_short_side'})['actionId'])
        self.assertEqual('avatar/clamp_avatar_ready_long_side',arm._instruction({'preset_id':'clamp_avatar_ready_long_side'})['actionId'])
        self.assertNotEqual(arm._instruction({'preset_id':'clamp_avatar_ready_short_side'}),arm._instruction({'preset_id':'clamp_avatar_ready_long_side'}))
        worker.call.assert_not_called()
