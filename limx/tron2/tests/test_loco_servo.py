"""TRON2 WF only. Real discovery and reader, captured DDS and WebSocket traffic."""
import asyncio
from contextlib import contextmanager
import json
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import aiohttp
import yaml

from device import Adapter
from main import load_settings
from wf_odom import now_ms


ROOT = Path(__file__).resolve().parents[1]
TOPIC = '/actucore/navi/cmd'
WF = 'WF_TRON2A_TEST'
STATUS = dict(status='WALK', working_mode='developer_mode', working_mode_valid=True,
              imu='OK', motor='OK', battery='91', sw_version='robot-tron2-r-2.8.7.20261214000000',
              collision_enable=True, collision_enable_valid=True,
              compliant_enable=False, compliant_enable_valid=True)
ODOM = {'pose_position':[1.,2.,0.], 'pose_orientation':[0.,0.,.7071,.7071],
        'twist_linear':[.31,.02,0.], 'twist_angular':[0.,0.,-.12]}


def settings(**entries):
    cfg = yaml.safe_load((ROOT/'config.yaml').read_text())
    for key, value in entries.items():
        if value is None:
            del cfg['plugins'][key]
        else:
            cfg['plugins'][key] = value
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp)/'config.yaml'
        path.write_text(yaml.safe_dump(cfg))
        with patch.dict(os.environ, CONFIG_PATH=str(path), TRON2_SERIAL='', TRON2_ROBOT_URL='ws://127.0.0.1:5000'):
            return load_settings()


def frame(seq=1):
    now = now_ms()
    return json.dumps({'schema':'motus.control/1', 'seq':seq, 'stamp_ms':now, 'obs_stamp_ms':now,
                       'ttl_ms':200, 'mode':'twist', 'source':'mcp__actucore__navi',
                       'priority':50, 'dof':6, 'values':[.4,0.,0.,0.,0.,.4]})


class Bus:
    def __init__(self):
        self.active = {}

    def subscribe_json(self, topic, receive):
        self.active[topic] = receive
        return topic

    def unsubscribe(self, topic):
        del self.active[topic]


class PreviewTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.make()

    def make(self, config=None, serial=WF, **updates):
        self.adapter = Adapter(lambda *_:None, config or settings())
        self.r = self.adapter.reader
        self.bus = Bus()
        if self.adapter.loco_servo:
            self.adapter.loco_servo.publisher = self.bus
        self.ws = self.r.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
        self.r.accept_info({'accid':serial, 'data':{**STATUS, **updates}})

    async def call(self, action, **kwargs):
        return await self.adapter.execute_tool('loco_servo', {'action':action, **kwargs})

    async def start(self):
        return await self.call('start', input_topic=TOPIC, input_topics=[TOPIC])

    async def packet(self, title, data, guid='test', serial=WF, stamp=None):
        payload = {'title':title, 'data':data, 'accid':serial, 'guid':guid,
                   'timestamp':now_ms() if stamp is None else stamp}
        self.ws.receive = AsyncMock(return_value=SimpleNamespace(type=aiohttp.WSMsgType.TEXT,
                                                                 data=json.dumps(payload)))
        await self.r.receive(self.ws, time.monotonic()+1)

    async def ack(self, result='success'):
        req = self.ws.send_json.await_args.args[0]
        self.assertEqual((req['title'], req['data']), ('request_enable_odom', {'enable':True}))
        await self.packet('response_enable_odom', {'result':result}, guid=req['guid'])

    async def feedback(self):
        return (await self.call('info'))['feedback']

    def test_no_extra_motion_options_in_config(self):
        for entry in [{'enabled':True,'dry_run':False}, {'enabled':'false'},
                      {'enabled':True,'subscribe_odom':'true'}, {'enabled':True,'subscribe_odom':1}]:
            with self.subTest(entry=entry), self.assertRaises(ValueError):
                settings(loco_servo=entry)

    def test_non_mapping_preview_settings_identify_the_config_path(self):
        for entry in (True, False, [], ['enabled'], 1, 'yes'):
            with self.subTest(entry=entry), self.assertRaisesRegex(ValueError, r'plugins\.loco_servo.*enabled'):
                settings(loco_servo=entry)

    def test_manifest_explains_the_wheel_foot_preview_gate(self):
        description = yaml.safe_load((ROOT/'driver.yaml').read_text())['description']
        for marker in ('loco_servo', 'loco_leg', 'WF_TRON2A_', 'wheel_foot', '只读'):
            self.assertIn(marker, description)

    async def test_packaged_defaults_and_old_mount(self):
        manifest = yaml.safe_load((ROOT/'driver.yaml').read_text())
        self.assertIn({'name':'loco_servo', 'type':'actuator'}, manifest['cards'])
        for config in [settings(), settings(loco_servo=None)]:
            self.make(config)
            tools = {t['name']:t for t in self.adapter.tools()}
            self.assertEqual(tools['loco_servo']['topic_in'][0]['format'], 'control/velocity')
            self.assertEqual(tools['loco_servo_arm']['topic_in'][0]['format'], 'control/joint')
            self.assertEqual((await self.start())['state'], 'ready')
            self.bus.active[TOPIC](frame())
            result = await self.call('info')
            self.assertTrue(result['dry_run'])
            self.assertFalse(result['physical_output'])
            self.assertFalse(result['motion_sent'])
            self.assertGreater(result['preview'][0], 0)
            self.assertEqual(result['feedback']['state'], 'disabled')
            self.assertIsNone(result['feedback']['axes']['vx']['value'])
            self.assertEqual(result['feedback']['battery_percent'], 91)
            self.assertEqual(result['control_interface']['limits']['upper'][1], 0)
            self.assertEqual(result['control_interface']['footprint']['half_width'], .239)
            await self.call('stop')
            self.ws.send_json.assert_not_called()

    async def test_disabled_or_no_lower_body(self):
        for config in [settings(loco_servo={'enabled':False}), settings(loco_leg={'enabled':False}),
                       settings(loco_servo=None, loco_leg=None)]:
            self.make(config)
            self.assertNotIn('loco_servo', [t['name'] for t in self.adapter.tools()])
            with self.assertRaises(ValueError):
                await self.start()
            self.ws.send_json.assert_not_called()

    async def test_wrong_identity_or_disconnected(self):
        for serial in ['DACH_TRON2A_TEST', 'SF_TRON2A_TEST', 'WF_OTHER', 'UNKNOWN']:
            self.make(serial=serial)
            self.assertNotIn('loco_servo', [t['name'] for t in self.adapter.tools()])
            with self.assertRaises(ValueError):
                await self.start()
            self.assertFalse(self.bus.active)
            self.ws.send_json.assert_not_called()
        self.make(serial=WF)
        self.assertIn('loco_servo', [t['name'] for t in self.adapter.tools()])
        self.r.disconnect('offline')
        self.assertNotIn('loco_servo', [t['name'] for t in self.adapter.tools()])
        with self.assertRaises(ValueError):
            await self.start()
        self.assertFalse(self.bus.active)
        self.ws.send_json.assert_not_called()

    async def test_refused_ros_cleanup_requires_explicit_stop_before_restart(self):
        self.assertEqual('ready', (await self.start())['state'])
        unsubscribe = self.bus.unsubscribe
        self.bus.unsubscribe = lambda topic: False
        with self.assertRaisesRegex(ValueError, '订阅清理失败'):
            await self.call('stop')
        with self.assertRaisesRegex(ValueError, '先停止并清理'):
            await self.start()
        self.bus.unsubscribe = unsubscribe
        self.assertEqual('idle', (await self.call('stop'))['state'])
        self.assertFalse(self.bus.active)

    async def test_sync_validation_cannot_be_mistaken_for_the_async_result(self):
        args = {'action':'start', 'input_topic':TOPIC}
        self.assertIsNone(self.adapter.call('loco_servo', args))
        self.assertFalse(self.bus.active)
        for invalid in ({'dry_run':False}, {'action':'move'}, {'vx':1}, {'_trace_id':'bad\n'}):
            with self.assertRaises(ValueError):
                self.adapter.call('loco_servo', invalid)
        self.assertFalse(self.bus.active)
        request = SimpleNamespace(json=AsyncMock(return_value={
            'jsonrpc':'2.0', 'id':42, 'method':'tools/call',
            'params':{'name':'loco_servo', 'arguments':args}}))
        reply = json.loads((await self.adapter.rpc(request)).body)
        self.assertEqual(reply['id'], 42)
        self.assertFalse(reply['result']['isError'])
        result = json.loads(reply['result']['content'][0]['text'])
        self.assertEqual(result['state'], 'ready')
        self.assertFalse(result['motion_sent'])
        self.assertFalse(result['physical_output'])
        self.assertIn(TOPIC, self.bus.active)
        await self.call('stop')
        self.assertFalse(self.bus.active)
        self.ws.send_json.assert_not_called()

    async def test_refusals_before_subscription(self):
        for args in [{}, {'input_topics':[TOPIC,TOPIC]}, {'input_topic':TOPIC,'input_topics':['/other']},
                     {'input_topic':TOPIC,'dry_run':False}, {'input_topic':TOPIC,'vx':.2}]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                await self.call('start', **args)
        self.adapter.walk.state = 'unconfirmed'
        with self.assertRaises(ValueError):
            await self.start()
        self.adapter.walk.state = 'idle'
        self.r._pose_servo = {}
        with self.assertRaises(ValueError):
            await self.start()
        self.r._pose_servo = None
        self.r.info['working_mode_valid'] = False
        with self.assertRaises(ValueError):
            await self.start()
        self.assertFalse(self.bus.active)
        self.ws.send_json.assert_not_called()

    async def test_preview_uses_read_only_adapter_status_on_start_and_resume(self):
        status = self.adapter.wf_preview_status()
        self.assertEqual(dict(status), {key: STATUS[key] for key in ('status', 'sw_version')})
        with self.assertRaises(TypeError):
            status['status'] = 'WALK'
        with patch.object(self.adapter, 'wf_preview_status', side_effect=ValueError('adapter busy')):
            with self.assertRaisesRegex(ValueError, 'adapter busy'):
                await self.start()
        self.assertFalse(self.bus.active)
        await self.start()
        await self.call('pause')
        self.adapter.arm_servo.running = True
        with self.assertRaisesRegex(ValueError, '其他运动请求占用'):
            await self.call('resume')
        self.adapter.arm_servo.paused = True
        self.assertEqual((await self.call('resume'))['state'], 'ready')
        await self.call('stop')
        self.ws.send_json.assert_not_called()

    async def test_preview_status_guards_do_not_start_subscriptions(self):
        self.opt_in()
        for owner, key, value in (
                (self.adapter, '_lower_stopping', True), (self.adapter, '_lower_closed', True),
                (self.adapter.stand, 'state', 'recovery_required'),
                (self.adapter.sit_down, 'task', asyncio.current_task()),
                (self.r, 'head_pending', True), (self.r, 'move_pending', True),
                (self.r, '_pose_servo', {}), (self.r, 'info_at', None)):
            with self.subTest(key=key), patch.object(owner, key, value), self.assertRaises(ValueError):
                await self.start()
        with patch.dict(os.environ, TRON2_MOTION_MAINTENANCE_FILE=__file__):
            with self.assertRaisesRegex(ValueError, '维护保护'):
                await self.start()
        self.assertFalse(self.bus.active or self.r._pose_feedback_leases)
        self.ws.send_json.assert_not_called()

    async def test_preempt_generation_and_reconnect(self):
        await self.start()
        old = self.bus.active[TOPIC]
        old(frame())
        await self.adapter.execute_tool('loco_leg', {'action':'stop'})
        self.assertEqual((await self.call('info'))['state'], 'paused')
        self.r.disconnect('offline')
        self.assertFalse(self.bus.active)
        self.r.ws = self.ws
        self.r.accept_info({'accid':WF, 'data':STATUS})
        self.assertEqual((await self.call('info'))['state'], 'idle')
        await self.start()
        old(frame(4))
        self.assertEqual((await self.call('info'))['accepted'], 0)
        self.bus.active[TOPIC](frame(5))
        self.assertEqual((await self.call('info'))['accepted'], 1)
        await self.call('stop')
        self.ws.send_json.assert_not_called()

    async def test_interrupt_reads_binding_under_lock_and_pauses_outside_it(self):
        await self.start()
        wheel = self.adapter.loco_servo
        lock = wheel._state_lock
        observed = threading.Event()
        paused = []
        dispatch = wheel.preview.dispatch

        class BindingLock:
            def __enter__(self):
                observed.set()
                lock.acquire()

            def __exit__(self, *_):
                lock.release()

        def trace(action, args):
            if action == 'pause':
                paused.append((wheel.bound_ws, lock.locked()))
            return dispatch(action, args)

        def manual():
            try:
                wheel.interrupt()
            finally:
                observed.set()

        with patch.object(wheel, '_state_lock', BindingLock()), patch.object(wheel.preview, 'dispatch', trace):
            # Interleave a manual interrupt with the locked binding update.
            with lock:
                wheel.bound_ws = None
                task = asyncio.create_task(asyncio.to_thread(manual))
                try:
                    self.assertTrue(await asyncio.to_thread(observed.wait, 1))
                finally:
                    wheel.bound_ws = self.ws
            await asyncio.wait_for(task, 1)
            self.assertEqual(paused, [(self.ws, False)])
            self.assertEqual((await self.call('info'))['state'], 'paused')
            await self.call('stop')
            wheel.interrupt()
            self.assertEqual(len(paused), 1)
        self.ws.send_json.assert_not_called()

    async def test_late_status_failure_cannot_pause_replacement_session(self):
        wheel = self.adapter.loco_servo
        for reconnect in (False, True):
            with self.subTest(reconnect=reconnect):
                await self.start()
                previous = self.ws
                checking, release = threading.Event(), threading.Event()
                owner = threading.get_ident()
                available = wheel._available

                def slow_check():
                    if threading.get_ident() == owner:
                        return available()
                    checking.set()
                    if not release.wait(2):
                        raise AssertionError('status check blocked lifecycle transition')
                    raise ValueError('old status invalid')

                with patch.object(wheel, '_available', slow_check):
                    delayed = asyncio.create_task(asyncio.to_thread(
                        wheel.receive, previous, {'title':'notify_robot_info', 'accid':WF}))
                    try:
                        self.assertTrue(await asyncio.to_thread(checking.wait, 1))
                        if reconnect:
                            self.r.disconnect('changed')
                            self.ws = self.r.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
                            self.r.accept_info({'accid':WF, 'data':STATUS})
                        else:
                            await self.call('stop')
                        self.assertEqual((await self.start())['state'], 'ready')
                    finally:
                        release.set()
                    await asyncio.wait_for(delayed, 1)
                self.assertEqual((await self.call('info'))['state'], 'ready')
                await self.call('stop')
                previous.send_json.assert_not_called()
                self.ws.send_json.assert_not_called()

    async def test_each_status_checks_maintenance_without_automatic_resume(self):
        with tempfile.TemporaryDirectory() as folder:
            marker = Path(folder) / 'motion-maintenance.json'
            with patch.dict(os.environ, TRON2_MOTION_MAINTENANCE_FILE=str(marker)):
                await self.start()
                await self.packet('notify_robot_info', STATUS)
                self.assertEqual((await self.call('info'))['state'], 'ready')
                marker.touch()
                await self.packet('notify_robot_info', STATUS)
                self.assertEqual((await self.call('info'))['state'], 'paused')
                marker.unlink()
                await self.packet('notify_robot_info', STATUS)
                self.assertEqual((await self.call('info'))['state'], 'paused')
                self.assertEqual((await self.call('resume'))['state'], 'ready')
                await self.call('stop')
        self.ws.send_json.assert_not_called()

    async def test_abnormal_status_pauses_without_automatic_resume(self):
        await self.start()
        self.bus.active[TOPIC](frame())
        await self.packet('notify_robot_info', {**STATUS,'status':'ERROR_FALLOVER'})
        self.assertEqual((await self.call('info'))['state'], 'paused')
        with self.assertRaises(ValueError):
            await self.call('resume')
        await self.packet('notify_robot_info', STATUS)
        self.assertEqual((await self.call('info'))['state'], 'paused')
        await self.call('stop')
        self.ws.send_json.assert_not_called()


    def opt_in(self, **status):
        self.make(settings(loco_servo={'enabled':True,'subscribe_odom':True}), **status)

    async def test_odom_old_firmware(self):
        for version in [None, 'robot-tron2-r-2.4.6.20260901211405', 'unknown-2.8.7']:
            self.opt_in(sw_version=version)
            await self.start()
            self.assertEqual((await self.feedback())['state'], 'firmware_unverified')
            await self.call('stop')
            self.ws.send_json.assert_not_called()

    async def test_odom_ack_and_feedback_only(self):
        self.opt_in()
        await self.start()
        await self.start()
        self.ws.send_json.assert_awaited_once()
        await self.packet('response_enable_odom', {'result':'success'}, guid='wrong')
        await self.packet('notify_odom', ODOM)
        self.assertEqual((await self.feedback())['state'], 'pending')
        await self.ack()
        await self.packet('notify_odom', ODOM, serial='WF_TRON2A_OTHER')
        self.assertEqual((await self.feedback())['state'], 'missing')
        await self.packet('notify_odom', ODOM)
        feedback = await self.feedback()
        self.assertEqual(feedback['state'], 'fresh')
        self.assertEqual(feedback['orientation_xyzw'], ODOM['pose_orientation'])
        axes = feedback['axes']
        self.assertEqual([v['value'] for v in axes.values()], [.31,.02,-.12])
        self.assertEqual([v['unit'] for v in axes.values()], ['m/s','m/s','rad/s'])
        self.assertTrue(axes['vy']['outside_command_range'])
        self.assertIsNone(feedback['estop'])
        self.assertFalse(feedback['physical_stop_verified'])
        with patch('wf_odom.now_ms', return_value=feedback['message_stamp_ms']+500):
            self.assertEqual((await self.feedback())['state'], 'stale')
        await self.packet('notify_odom', ODOM, stamp=feedback['message_stamp_ms'])
        self.assertEqual((await self.feedback())['state'], 'conflict')
        await self.call('stop')
        await self.call('stop')
        writes = [c.args[0] for c in self.ws.send_json.await_args_list]
        self.assertEqual([(p['title'],p['data']) for p in writes],
                         [('request_enable_odom',{'enable':value}) for value in (True,False)])
        self.assertFalse(self.r._pose_feedback_leases)

    async def test_malformed_feedback_never_becomes_zero(self):
        self.opt_in()
        await self.start()
        await self.ack()
        for field,value in [('twist_linear',[True,0,0]), ('twist_angular',[0,0]),
                            ('pose_orientation',[0,0,0,0]), ('pose_position',None)]:
            await asyncio.sleep(.003)
            await self.packet('notify_odom', {**ODOM,field:value})
            feedback = await self.feedback()
            self.assertEqual(feedback['state'], 'invalid')
            self.assertIn(field, feedback['field'])
            self.assertIsNone(feedback['axes']['wz']['value'])
        await self.packet('notify_odom', ODOM, stamp=now_ms()+30000)
        self.assertEqual((await self.feedback())['field'], 'timestamp')
        await self.call('stop')

    async def test_rejected_timeout_and_disconnect(self):
        self.opt_in()
        await self.start()
        await self.ack('fail_unsupported_robot')
        await self.packet('notify_odom', ODOM)
        self.assertEqual((await self.feedback())['state'], 'rejected')
        self.assertFalse(self.r._pose_feedback_leases)
        await self.call('stop')
        self.ws.send_json.assert_awaited_once()
        await self.start()
        self.adapter.loco_servo.odom.started -= 10
        await self.ack()
        self.assertEqual((await self.feedback())['state'], 'ack_timeout')
        self.assertFalse(self.r._pose_feedback_leases)
        self.r.disconnect('lost')
        self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
        self.assertEqual(self.ws.send_json.await_count, 2)

    async def test_send_failure_releases_local_subscriptions(self):
        self.opt_in()
        self.ws.send_json.side_effect = asyncio.TimeoutError
        with self.assertRaises(ValueError):
            await self.start()
        self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
        self.assertEqual((await self.call('info'))['state'], 'idle')
        self.assertEqual((await self.feedback())['state'], 'send_unconfirmed')
        self.ws.send_json.assert_awaited_once()
        with self.assertRaises(ValueError):
            await self.start()
        self.ws.send_json.assert_awaited_once()
        self.ws.send_json.side_effect = None
        await self.call('stop')
        self.assertEqual(self.writes(), [True, False])

    def writes(self):
        return [c.args[0]['data']['enable'] for c in self.ws.send_json.await_args_list]

    async def test_failed_start_closes_and_requires_matching_disable_ack(self):
        self.opt_in()
        async def become_busy(packet):
            await asyncio.sleep(0)
            self.r.move_pending = True
        self.ws.send_json.side_effect = become_busy
        with self.assertRaisesRegex(ValueError, '占用'):
            await self.start()
        self.assertEqual(self.writes(), [True, False])
        self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
        self.r.move_pending = None
        self.ws.send_json.side_effect = None
        first, close = [c.args[0] for c in self.ws.send_json.await_args_list]
        await self.packet('response_enable_odom', {'result':'success'}, guid=first['guid'])
        with self.assertRaises(ValueError):
            await self.start()
        await self.call('stop')
        self.assertEqual(self.writes(), [True, False])
        await self.packet('response_enable_odom', {'result':'success'}, guid=close['guid'])
        await self.start()
        self.assertEqual(self.writes(), [True, False, True])
        await self.call('stop')

    async def test_disable_failure_blocks_start_even_after_timeout(self):
        self.opt_in()
        await self.start()
        self.ws.send_json.side_effect = asyncio.TimeoutError
        with self.assertRaises(ValueError):
            await self.call('stop')
        self.ws.send_json.side_effect = None
        with self.assertRaises(ValueError):
            await self.start()
        await self.call('stop')
        self.adapter.loco_servo.odom.started -= 10
        self.assertEqual((await self.feedback())['state'], 'disable_unconfirmed')
        with self.assertRaises(ValueError):
            await self.start()
        self.assertEqual(self.writes(), [True, False, False])

    async def test_timeout_without_packet_releases_polling_on_info(self):
        self.opt_in()
        await self.start()
        self.adapter.loco_servo.odom.started -= 10
        self.assertEqual((await self.feedback())['state'], 'ack_timeout')
        self.assertFalse(self.r._pose_feedback_leases)
        await self.call('stop')

    async def test_off_loop_timeout_releases_polling_on_the_owner_loop_once(self):
        self.opt_in()
        owner = threading.get_ident()
        events = []
        lease = self.r.pose_feedback

        @contextmanager
        def track():
            with lease():
                events.append(('enter', threading.get_ident()))
                try:
                    yield
                finally:
                    events.append(('exit', threading.get_ident()))

        with patch.object(self.r, 'pose_feedback', track):
            await self.start()
        wheel = self.adapter.loco_servo
        wheel.odom.started -= 10
        def snapshot(health):
            if health:
                return self.adapter.health_data()['wf_feedback']
            return wheel.preview.dispatch('info', {})['feedback']

        snapshots = await asyncio.gather(*(asyncio.to_thread(snapshot, i % 2) for i in range(4)))
        await asyncio.sleep(0)
        self.assertTrue(all(s['state'] == 'ack_timeout' for s in snapshots))
        self.assertEqual([('enter', owner), ('exit', owner)], events)
        self.assertFalse(self.r._pose_feedback_leases)
        self.assertEqual(self.writes(), [True])
        await self.call('stop')

    async def test_setup_failure_releases_binding_and_lease_before_retry(self):
        loop = asyncio.get_running_loop()
        for method in ('pose_feedback', 'call_later'):
            with self.subTest(method=method):
                self.opt_in()
                source = self.r if method == 'pose_feedback' else loop
                with patch.object(source, method, side_effect=RuntimeError('setup failed')):
                    with self.assertRaisesRegex(RuntimeError, 'setup failed'):
                        await self.start()
                self.assertIsNone(self.adapter.loco_servo.bound_ws)
                self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
                self.ws.send_json.assert_not_called()
                await self.start()
                self.assertEqual(self.writes(), [True])
                await self.call('stop')

    async def test_late_timeout_cleanup_never_releases_the_new_lease(self):
        self.opt_in()
        await self.start()
        wheel = self.adapter.loco_servo
        wheel.odom.started -= 10
        loop = asyncio.get_running_loop()
        with patch.object(loop, 'call_soon_threadsafe') as queue:
            worker = threading.Thread(target=wheel.feedback)
            worker.start()
            worker.join(timeout=1)
            self.assertFalse(worker.is_alive())
            queue.assert_called_once()
        self.r.disconnect('changed')
        self.ws = self.r.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
        self.r.accept_info({'accid':WF, 'data':STATUS})
        await self.start()
        new = wheel.odom
        callback, *args = queue.call_args.args
        callback(*args)
        self.assertEqual(len(self.r._pose_feedback_leases), 1)
        self.assertIs(new, wheel.odom)
        self.assertEqual('pending', (await self.feedback())['state'])
        await self.call('stop')
        self.assertFalse(self.r._pose_feedback_leases)

    async def test_concurrent_snapshot_cannot_mix_old_velocity_and_new_stamp(self):
        self.opt_in()
        await self.start()
        await self.ack()
        first = now_ms()
        await self.packet('notify_odom', ODOM, stamp=first)
        wheel = self.adapter.loco_servo
        reading, replaced = threading.Event(), threading.Event()

        def clock():
            if not reading.is_set():
                reading.set()  # info has already selected the old velocity.
                replaced.wait(.25)
            return first + 2

        def replace():
            try:
                wheel.receive(self.ws, {'title':'notify_odom', 'accid':WF, 'timestamp':first + 1,
                                       'data':{**ODOM, 'twist_linear':[.9, 0., 0.]}})
            finally:
                replaced.set()

        with patch('wf_odom.now_ms', side_effect=clock):
            read = asyncio.create_task(asyncio.to_thread(wheel.feedback))
            self.assertTrue(await asyncio.to_thread(reading.wait, 1))
            await asyncio.to_thread(replace)
            old = await read
            new = wheel.feedback()
        self.assertEqual((first, .31), (old['message_stamp_ms'], old['axes']['vx']['value']))
        self.assertEqual((first + 1, .9), (new['message_stamp_ms'], new['axes']['vx']['value']))
        await self.call('stop')

    async def test_timeout_without_packet_or_info_releases_polling(self):
        self.opt_in()
        self.r.settings['response_timeout_seconds'] = .04
        await self.start()
        await asyncio.sleep(.08)
        self.assertFalse(self.r._pose_feedback_leases)
        self.assertEqual(self.adapter.loco_servo.odom.state, 'ack_timeout')
        await self.call('stop')

    async def test_disconnect_during_start_never_disables_another_connection(self):
        self.opt_in()
        old = self.ws
        async def change_connection(packet):
            self.r.disconnect('changed')
            self.ws = self.r.ws = SimpleNamespace(closed=False, send_json=AsyncMock())
            self.r.accept_info({'accid':WF, 'data':STATUS})
        old.send_json.side_effect = change_connection
        with self.assertRaises(ValueError):
            await self.start()
        old.send_json.assert_awaited_once()
        self.ws.send_json.assert_not_called()
        self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
        await self.start()
        self.assertEqual(self.writes(), [True])
        await self.call('stop')

    async def test_cancel_and_early_disable_ack(self):
        self.opt_in()
        in_flight = asyncio.Event()
        async def send(packet):
            if packet['data']['enable']:
                in_flight.set()
                await asyncio.Event().wait()
            else:
                await self.packet('response_enable_odom', {'result':'success'}, guid=packet['guid'])
        self.ws.send_json.side_effect = send
        task = asyncio.create_task(self.start())
        await asyncio.wait_for(in_flight.wait(), 1)
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        self.assertEqual(self.writes(), [True, False])
        self.assertFalse(self.r._pose_feedback_leases or self.bus.active)
        self.assertEqual((await self.feedback())['state'], 'disable_confirmed')

    async def test_malformed_enable_and_negative_disable_keep_ownership(self):
        self.opt_in()
        await self.start()
        await self.ack(None)
        self.assertEqual((await self.feedback())['state'], 'pending')
        await self.call('stop')
        await self.packet('response_enable_odom', {'result':'fail'},
                          guid=self.ws.send_json.await_args.args[0]['guid'])
        self.assertEqual((await self.feedback())['state'], 'disable_unconfirmed')
        with self.assertRaises(ValueError):
            await self.start()
        self.assertEqual(self.writes(), [True, False])
