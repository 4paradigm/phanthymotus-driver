"""Two-master forwarding is lease/state gated; MPC remains the producer."""
import importlib.util
import json
from pathlib import Path
import threading
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import types
import unittest
from unittest.mock import patch, Mock

from upper_velocity_bridge import UpperVelocityBridge, stream_source

spec=importlib.util.spec_from_file_location('upper_bridge_remote',Path(__file__).resolve().parents[1]/'host/upper_velocity_bridge.py')
remote=importlib.util.module_from_spec(spec);spec.loader.exec_module(remote)
# The actual SSH payload prepends the keyboard module's standard imports.
import math
remote.math=math


class BridgeGateTests(unittest.TestCase):
    def test_new_bridge_confirms_hold_before_starting_observer(self):
        request = {'upper_master': 'upper-master'}
        with patch('builtins.open'), patch('fcntl.flock'), \
                patch.object(remote, 'UpperInputGate', create=True) as gate, \
                patch.object(remote, 'run_owned_bridge') as run:
            gate.return_value.select.side_effect = RuntimeError('hold unconfirmed')
            with self.assertRaisesRegex(RuntimeError, 'hold unconfirmed'):
                remote.run_bridge(request)
            gate.return_value.select.assert_called_once_with('hold')
            run.assert_not_called()

    def test_parent_holds_current_inputs_when_observer_was_killed(self):
        observer = Mock(exitcode=-9)
        observer.is_alive.return_value = False
        stopping = threading.Event()
        with patch.object(remote, 'UpperInputGate', create=True) as gate:
            remote.stop_upper_observer(observer, stopping, 'upper-master')
        self.assertTrue(stopping.is_set())
        gate.assert_called_once_with('upper-master')
        gate.return_value.select.assert_called_once_with('hold')

    def test_native_task_rejection_is_not_feedback_for_disabled_upper_controller(self):
        gate = remote.status_belongs_to_upper
        self.assertFalse(gate(10., 0, 0, 0, True, False, 9., 10.1))
        self.assertFalse(gate(10., 1, 1, 1, True, False, 9., 10.1))
        self.assertFalse(gate(10., 2, 2, 2, False, True, 9., 10.1))

    def test_upper_owner_still_receives_real_rejections_while_enabled(self):
        for owner in (1, 2):
            self.assertTrue(remote.status_belongs_to_upper(
                10., owner, owner, owner, True, True, 9., 10.1))

    def test_rejection_buffered_across_handoff_or_enable_cannot_shutdown_upper(self):
        gate = remote.status_belongs_to_upper
        self.assertFalse(gate(10., 0, 2, 2, True, True, 9., 10.1))
        self.assertFalse(gate(10., 1, 2, 2, True, True, 9., 10.1))
        self.assertFalse(gate(10., 2, 2, -1, True, True, 9., 10.1))
        self.assertFalse(gate(10., 2, 2, 2, True, True, 10.05, 10.1))
        self.assertFalse(gate(9., 2, 2, 2, True, True, 8., 10.1))

    def test_ready_wait_checks_current_control_and_actual_bridge_ack(self):
        b = types.SimpleNamespace()
        bridge = UpperVelocityBridge(b)
        bridge.thread = Mock()
        bridge.thread.is_alive.return_value = True
        bridge.remote_state = 'blocked'
        check = Mock()
        def progress(_):bridge.remote_state = 'ready'
        with patch.object(bridge.closed, 'wait', side_effect=progress):
            bridge.wait_remote_ready(check)
        self.assertGreaterEqual(check.call_count, 2)
        bridge.remote_state = 'ready'
        with self.assertRaisesRegex(RuntimeError, 'operator_stop'):
            bridge.wait_remote_ready(Mock(side_effect=RuntimeError('operator_stop')))
        bridge.error = 'disconnected'
        with self.assertRaisesRegex(RuntimeError, 'bridge_failed'):
            bridge.wait_remote_ready(lambda:None)

    def test_actual_assembled_payload_defines_every_bridge_dependency(self):
        navigation = (Path(__file__).resolve().parents[1]/'host/navigation_rpc.py').read_text()
        # An embedded main guard, including a different quote style, must not
        # truncate any of the protocol helpers in the outer payload.
        for text in (navigation, navigation.replace("'__main__'", '"__main__"')):
            namespace = {'__name__': 'assembled_payload_test'}
            exec(compile(stream_source(text), 'bridge_payload.py', 'exec'), namespace)
            self.assertEqual(namespace['NAVIGATION_SOURCE'], text)
            self.assertEqual(namespace['LOGSAFE_SOURCE'],
                             (Path(__file__).resolve().parents[3]/'common/logsafe.py').read_text())
            for name in ('receive', 'dispatch_proxy', 'run_bridge', 'upper_observer', 'UpperInputGate'):
                self.assertTrue(callable(namespace.get(name)), name)

    @unittest.skipIf(sys.platform=='win32','observer requires fork')
    def test_observer_logging_is_atomic_and_preserves_protocol_fd_and_child_inheritance(self):
        import subprocess
        navigation=(Path(__file__).resolve().parents[1]/'host/navigation_rpc.py').read_text()
        payload=stream_source(navigation)
        code='''import multiprocessing,json,sys,types,os,logging,subprocess
N={'__name__':'observer_logging_test'}
exec(compile(PAYLOAD,'bridge.py','exec'),N)
def child():
 before=os.fstat(1)
 logger=logging.getLogger('library')
 logger.handlers=[logging.StreamHandler(sys.stdout)];logger.propagate=False
 sys.modules['ctypes']=types.SimpleNamespace(CDLL=lambda *a:types.SimpleNamespace(prctl=lambda *a:None))
 N['os'].getppid=iter([1,2]).__next__
 N['upper_observer']({},None,None,None,None,None,None)
 after=os.fstat(1)
 assert (before.st_dev,before.st_ino)==(after.st_dev,after.st_ino)
 assert sys.stdout.fileno()==sys.__stdout__.fileno()==1
 logger.warning('diagnostic\\x00\\x1b'+('x'*12000))
 subprocess.run([sys.executable,'-c',"print('inherited protocol stdout')"],check=True)
p=multiprocessing.get_context('fork').Process(target=child)
p.start();p.join(5)
assert p.exitcode==0,p.exitcode
print(json.dumps({'state':'held'}),flush=True)
'''
        result=subprocess.run([sys.executable,'-'],input='PAYLOAD='+repr(payload)+'\n'+code,
                              text=True,capture_output=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr[-300:])
        lines=result.stdout.splitlines()
        self.assertEqual(lines[0],'inherited protocol stdout')
        self.assertEqual(json.loads(lines[1]),{'state':'held'})
        self.assertEqual(len(lines),2)
        self.assertIn('diagnostic',result.stderr)
        self.assertNotIn('\x00',result.stderr);self.assertNotIn('\x1b',result.stderr)
        self.assertLess(len(result.stderr.encode()),4096)

    def test_bridge_keeps_exclusive_lock_after_creating_shared_ownership_state(self):
        import tempfile
        import fcntl
        with tempfile.TemporaryDirectory() as directory:
            lock_path = str(Path(directory)/'bridge.lock')
            builtin_open = open
            def redirect(path, *args, **kwargs):
                return builtin_open(lock_path if path == '/tmp/motus-upper-velocity-bridge.lock' else path,
                                    *args, **kwargs)
            def check_lock():
                with builtin_open(lock_path, 'a') as other:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
            def start():
                check_lock()
                raise RuntimeError('test_stop_before_ros')
            context = Mock()
            context.Process.return_value.start.side_effect = start
            with patch('builtins.open', side_effect=redirect), \
                    patch.object(remote.multiprocessing, 'get_context', return_value=context), \
                    patch.object(remote, 'UpperInputGate', create=True) as gate:
                gate.return_value.select.side_effect = lambda owner: check_lock()
                with self.assertRaisesRegex(RuntimeError, 'test_stop_before_ros'):
                    remote.run_bridge({'upper_master': 'upper-master'})
                gate.return_value.select.assert_called_once_with('hold')

    def state(self):
        return types.SimpleNamespace(manual_mode=False,mapping=False,soft_estop=False,
            estop=False,bumper=False,driver_error=False,driver_enable=True)

    def test_only_fresh_authorized_healthy_auto_velocity_is_forwarded(self):
        state=self.state();sample=(10.,True,[.1,0.,0.,0.,0.,.2])
        self.assertEqual(remote.bridge_values(sample,(state,10.),True,10.1),sample[2])
        for cause in ('lease','sample_old','feedback_old','disabled','manual_mode','mapping','soft_estop','estop','bumper','driver_error','driver_enable'):
            with self.subTest(cause=cause):
                state=self.state();candidate=sample;stamp=10.;allowed=True
                if cause=='lease':allowed=False
                elif cause=='sample_old':candidate=(9.,True,sample[2])
                elif cause=='feedback_old':stamp=9.
                elif cause=='disabled':candidate=(10.,False,sample[2])
                else:setattr(state,cause,cause!='driver_enable')
                self.assertEqual(remote.bridge_values(candidate,(state,stamp),allowed,10.1),[0.]*6)

    def test_invalid_mpc_velocity_cannot_become_direct_chassis_command(self):
        for values in ([float('nan'),0,0,0,0,0],[.9,0,0,0,0,0],[0,0,.1,0,0,0],[0,0,0,0,0,1.1]):
            with self.assertRaisesRegex(RuntimeError,'upper_bridge_invalid_velocity'):
                remote.bridge_values((10.,True,values),(self.state(),10.),True,10.1)

    def test_driver_ownership_excludes_navigation_mapping_preparation_and_stop(self):
        state=types.SimpleNamespace(motion_blocked=False,read=lambda key:(True,10.))
        bundle=types.SimpleNamespace(tracker=types.SimpleNamespace(lock=threading.RLock(),
            _active={'base':('id','base_drive',threading.Event())}),_closing=False,_transition=None,
            state=state,_stop_epoch=2,ros1=types.SimpleNamespace(connection=(True,1)),
            _upper_route_key=(2,(True,1)),spatial=types.SimpleNamespace(mapping_active=lambda:False))
        bridge=UpperVelocityBridge(bundle)
        self.assertTrue(bridge.allowed())
        for owner in ('controlled_spatial','mapping_keyboard'):
            bundle.tracker._active['base']=('id',owner,threading.Event())
            self.assertFalse(bridge.allowed())
        bundle.tracker._active['base']=('id','base_servo',threading.Event())
        self.assertTrue(bridge.allowed())
        bundle._transition={};self.assertFalse(bridge.allowed())
        bundle._transition=None;state.motion_blocked=True;self.assertFalse(bridge.allowed())
        state.motion_blocked=False;bundle._stop_epoch+=1;self.assertFalse(bridge.allowed())

    def test_stream_failure_invalidates_previously_cached_route(self):
        bundle=types.SimpleNamespace(tracker=types.SimpleNamespace(lock=threading.RLock()),
            spatial=types.SimpleNamespace(client=object()),_upper_route_key='previous')
        bridge=UpperVelocityBridge(bundle)
        with patch('upper_velocity_bridge.BridgeStream',side_effect=ConnectionError('no link')):
            bridge._run()
        self.assertIsNone(bundle._upper_route_key)
        self.assertIsNotNone(bridge.error)
        self.assertTrue(bridge.ready.is_set())

    def test_missing_stop_confirmation_persists_a_fence_instead_of_claiming_idle(self):
        for confirmed in (False,True):
            with self.subTest(confirmed=confirmed):
                bundle=types.SimpleNamespace(tracker=types.SimpleNamespace(lock=threading.RLock()),
                    state=types.SimpleNamespace(motion_blocked=False),
                    spatial=types.SimpleNamespace(client=object(),record_preparation_unresolved=Mock()),
                    _upper_route_key=None)
                bridge=UpperVelocityBridge(bundle)
                replies=iter([{'state':'held','nonce':'n'}, {'state':'ready','nonce':'next','seq':0},
                    {'state':'stopped','stationary':confirmed,'bridge_zero_sent':True}])
                def read(timeout):
                    reply=next(replies)
                    if reply.get('state')=='ready':bridge.stop_event.set()
                    return reply
                stream=types.SimpleNamespace(read=read,send=lambda value:None,stop=lambda:None,close=lambda:None)
                with patch('upper_velocity_bridge.BridgeStream',return_value=stream), \
                        patch.object(bridge,'allowed',return_value=False), patch.object(bridge,'owner',return_value='hold'):
                    bridge._run()
                if confirmed:
                    bundle.spatial.record_preparation_unresolved.assert_not_called()
                    self.assertFalse(bundle.state.motion_blocked)
                else:
                    self.assertTrue(bundle.state.motion_blocked)
                    bundle.spatial.record_preparation_unresolved.assert_called_once_with('upper_bridge_stop_unconfirmed')

    def test_close_failure_cannot_skip_persisting_unconfirmed_stop_fence(self):
        bundle=types.SimpleNamespace(tracker=types.SimpleNamespace(lock=threading.RLock()),
            state=types.SimpleNamespace(motion_blocked=False),
            spatial=types.SimpleNamespace(client=object(),record_preparation_unresolved=Mock()),
            _upper_route_key=None)
        bridge=UpperVelocityBridge(bundle)
        replies=iter([{'state':'held','nonce':'n'}, {'state':'ready','nonce':'next','seq':0},
                      {'state':'stopped','stationary':False,'bridge_zero_sent':True}])
        def read(timeout):
            reply=next(replies)
            if reply.get('state')=='ready':bridge.stop_event.set()
            return reply
        stream=types.SimpleNamespace(read=read,send=lambda value:None,stop=lambda:None,
                                     close=Mock(side_effect=OSError('ssh pipe closed')))
        with patch('upper_velocity_bridge.BridgeStream',return_value=stream), \
                patch.object(bridge,'allowed',return_value=False), patch.object(bridge,'owner',return_value='hold'):
            with self.assertRaisesRegex(OSError,'ssh pipe closed'):
                bridge._run()
        self.assertTrue(bundle.state.motion_blocked)
        bundle.spatial.record_preparation_unresolved.assert_called_once_with('upper_bridge_stop_unconfirmed')

    def remote_bundle(self):
        p=patch.object(UpperVelocityBridge,'ensure');p.start();self.addCleanup(p.stop)
        enabled=[True]
        spatial=types.SimpleNamespace(mapping_active=lambda:False,unresolved=lambda:False)
        tracker=types.SimpleNamespace(lock=threading.RLock(),_active={},finish=lambda *args:None)
        bundle=types.SimpleNamespace(tracker=tracker,_closing=False,_transition=None,
            state=types.SimpleNamespace(motion_blocked=False,confirmed_enable=lambda:enabled[0],
                read=lambda key:(True,10.)),_stop_epoch=3,ros1=types.SimpleNamespace(connection=(True,1),motion_ready=True),
            sensors=types.SimpleNamespace(require_profile=lambda:None),
            _upper_route_key=(3,(True,1)),spatial=spatial)
        return bundle,enabled

    def test_idle_upper_route_returns_remote_but_all_base_owners_and_stops_block_it(self):
        bundle,enabled=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        self.assertEqual(bridge.owner(),'remote')
        for tool in ('base_drive','base_servo','controlled_spatial','mapping_keyboard'):
            bundle.tracker._active={'base':('id',tool,None)}
            self.assertEqual(bridge.owner(),'card' if tool in ('base_drive','base_servo') else 'hold')
        bundle.tracker._active={}
        bundle.state.motion_blocked=True;self.assertEqual(bridge.owner(),'hold')
        bundle.state.motion_blocked=False;enabled[0]=False;self.assertEqual(bridge.owner(),'hold')
        enabled[0]=True;bundle.spatial.mapping_active=lambda:True;self.assertEqual(bridge.owner(),'hold')

    def test_boot_zero_input_opens_card_gate_without_forwarding_motion(self):
        bundle, _ = self.remote_bundle()
        bridge = UpperVelocityBridge(bundle)
        bundle.state.motion_blocked = True
        bundle._upper_route_key = None
        bundle._transition = {'tool': 'boot_remote_ready'}
        self.assertEqual(bridge.owner(), 'hold')
        bundle._transition['boot_zero_input'] = True
        self.assertEqual(bridge.owner(), 'card')
        self.assertFalse(bridge.allowed())
        bundle._transition = {'tool': 'controlled_spatial', 'boot_zero_input': True}
        self.assertEqual(bridge.owner(), 'hold')

    def test_input_handoff_requires_new_ack_and_checks_cancellation(self):
        bundle, _ = self.remote_bundle()
        bridge = UpperVelocityBridge(bundle)
        bridge.thread = Mock()
        bridge.thread.is_alive.return_value = True
        bridge.input_owner = 'card'
        with self.assertRaisesRegex(RuntimeError, 'input_owner_unconfirmed'):
            bridge.wait_input_owner('card', lambda: None, timeout=.01)
        def acknowledge():
            bridge.input_ack_count += 1
        bridge.wait_input_owner('card', acknowledge)
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            bridge.wait_input_owner('card', Mock(side_effect=RuntimeError('cancelled')))

    def test_completed_native_navigation_requests_handoff_without_resuming_a_paused_body(self):
        bundle,enabled=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle.start_motion=Mock(return_value=('id',None))
        bundle.tracker.finish=Mock()
        bundle._upper_route_key=None
        enabled[0]=False
        bridge.request_return('controlled_spatial')
        bridge.consider_return()
        bundle.start_motion.assert_not_called()
        # A later explicit operator enable permits a guarded handoff.
        enabled[0]=True
        bridge.consider_return()
        bridge.return_thread.join(1)
        self.assertEqual(bundle.start_motion.call_args.args[:2],('base','remote_control'))
        self.assertEqual(bundle.start_motion.call_args.kwargs['request_epoch'],3)
        bundle.tracker.finish.assert_called_once()

    def test_stop_epoch_revokes_a_pending_automatic_remote_return(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle.start_motion=Mock()
        bridge.request_return('controlled_spatial')
        bundle._stop_epoch+=1
        bridge.consider_return()
        self.assertFalse(bridge.return_requested)
        bundle.start_motion.assert_not_called()

    def test_navigation_completion_defers_remote_return_for_ten_idle_seconds(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None
        bundle.start_motion=Mock(return_value=('id',None));bundle.tracker.finish=Mock()
        with patch('upper_velocity_bridge.time.monotonic',return_value=100.):
            bridge.request_return('controlled_spatial',{'completion_basis':'native_task_id_arrival_map_pose_and_fresh_stationary_odometry'})
        with patch('upper_velocity_bridge.time.monotonic',return_value=109.9):
            bridge.consider_return()
            bundle.start_motion.assert_not_called()
        with patch('upper_velocity_bridge.time.monotonic',return_value=110.1):
            bridge.consider_return()
            bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()

    def test_card_automatic_enable_cannot_bypass_navigation_idle_window(self):
        bundle,enabled=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None;bundle.start_motion=Mock(return_value=('id',None))
        bridge.last_control=False;enabled[0]=True
        bundle.tracker._active={'base':'navigation'}
        bridge.consider_return()
        self.assertFalse(bridge.external_resume)
        bundle.tracker._active.clear()
        bridge.external_resume=True  # Even an older enable edge must expire.
        with patch('upper_velocity_bridge.time.monotonic',return_value=100.):
            bridge.request_return('controlled_spatial',{'completion_basis':'native_task_id_arrival'})
        with patch('upper_velocity_bridge.time.monotonic',return_value=105.):
            bridge.consider_return()
        bundle.start_motion.assert_not_called()
        self.assertFalse(bridge.external_resume)

    def test_new_navigation_defers_a_pending_remote_return_again(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        with patch('upper_velocity_bridge.time.monotonic',return_value=200.):
            bridge.defer_return()
        self.assertEqual(bridge.return_after,210.)

    def test_idle_monitor_does_not_race_first_boot_handoff(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle.spatial.boot_remote_pending=Mock(return_value=True)
        bundle._upper_route_key=None
        bundle.start_motion=Mock()
        bridge.consider_return()
        bundle.start_motion.assert_not_called()
        self.assertIsNone(bridge.return_thread)

    def test_reconnect_rebuilds_only_existing_unblocked_enable_without_enable_call(self):
        bundle,enabled=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None
        bundle.start_motion=Mock(return_value=('id',None));bundle.tracker.finish=Mock()
        bundle.state.motion_blocked=True
        bridge.consider_return();bundle.start_motion.assert_not_called()
        bundle.state.motion_blocked=False;bundle.ros1.connection=(True,2)
        bridge.consider_return();bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()
        self.assertEqual(bundle.start_motion.call_args.args[:2],('base','remote_control'))

    def test_startup_bridge_readiness_retries_without_control_writes_or_pause(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None;bundle.start_motion=Mock(return_value=('id',None))
        bridge.ensure=Mock(side_effect=[RuntimeError('not_ready'),None])
        bridge.consider_return();bridge.return_thread.join(1)
        self.assertTrue(bridge.return_requested)
        self.assertFalse(bundle.state.motion_blocked)
        bundle.start_motion.assert_not_called()
        self.assertEqual(bridge.remote_stage,'bridge_start')
        bridge.remote_retry_at=0.
        bridge.consider_return();bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()

    def test_startup_waits_for_publisher_connections_before_bridge_or_control(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None;bundle.ros1.motion_ready=False
        bundle.start_motion=Mock();bridge.ensure=Mock()
        bridge.consider_return();bridge.return_thread.join(1)
        bridge.ensure.assert_not_called();bundle.start_motion.assert_not_called()
        self.assertTrue(bridge.return_requested)

    def test_normal_upper_completion_uses_existing_route_instead_of_repreparing(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle.start_motion=Mock()
        bridge.request_return('base_drive')
        bridge.consider_return()
        bundle.start_motion.assert_not_called()
        self.assertEqual(bridge.owner(),'remote')
        self.assertFalse(bridge.return_requested)

    def test_non_base_active_card_does_not_block_restart_or_external_enable_remote_return(self):
        bundle,enabled=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None
        bundle.tracker._active={'head':('h1','head_servo')}
        bundle.start_motion=Mock(return_value=('id',None));bundle.tracker.finish=Mock()
        bridge.consider_return();bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()
        self.assertEqual(bundle.start_motion.call_args.args[:2],('base','remote_control'))

        # External operator re-enable while head_servo is active also restores remote.
        bundle.start_motion.reset_mock();bundle.tracker.finish.reset_mock()
        enabled[0]=False
        bridge.consider_return()
        enabled[0]=True
        bridge.consider_return();bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()

    def test_transient_transition_at_connect_defers_remote_return_until_transition_ends(self):
        bundle,_=self.remote_bundle();bridge=UpperVelocityBridge(bundle)
        bundle._upper_route_key=None
        bundle._transition={'action':'prepare_motion','tool':'head_servo'}
        bundle.start_motion=Mock(return_value=('id',None));bundle.tracker.finish=Mock()
        bridge.consider_return()
        bundle.start_motion.assert_not_called()
        self.assertIsNone(bridge.observed_connection)
        bundle._transition=None
        bridge.consider_return();bridge.return_thread.join(1)
        bundle.start_motion.assert_called_once()
        self.assertEqual(bridge.observed_connection,bundle.ros1.connection)
