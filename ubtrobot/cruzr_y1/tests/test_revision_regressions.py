"""Public audio dispatch and cancellation under stalled vendor I/O."""
import base64
import importlib.util
from pathlib import Path
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch
from cards import BaseDrivePlugin, MotionGate
from chest_panel import ChestPanelPlugin
from lift import LiftPlugin
from interaction import SpeakerPlugin
from device import WorkerClient, WorkerError

spec = importlib.util.spec_from_file_location('revision_audio_host', Path(__file__).resolve().parents[1]/'deploy/android_worker.py')
host = importlib.util.module_from_spec(spec)
spec.loader.exec_module(host)


class RevisionTests(unittest.TestCase):
    def test_public_volume_dispatch_reaches_host_without_starting_audio(self):
        card = SpeakerPlugin('test', None)
        playback = host.PcmPlayback()
        with patch('interaction.android_call', side_effect=lambda method, **args: playback.call(method.split('.')[1], args)), patch.object(host, 'adb', side_effect=AssertionError('volume must not invoke ADB')):
            self.assertEqual(100, card.dispatch('get_volume', {})['volume'])
            for volume in (0, 25.5, 100):
                self.assertEqual(volume, card.dispatch('set_volume', {'volume':volume})['volume'])
                self.assertEqual(volume, card.dispatch('get_volume', {})['volume'])
            for volume in (-1, 101, True, float('nan'), '30'):
                self.assertEqual('error', card.dispatch('set_volume', {'volume':volume})['state'])
        self.assertIsNone(card.session)
        raw = struct.pack('<4h', -32768, -100, 100, 32767)
        self.assertEqual(raw, playback._gain(raw))
        playback.volume = 50
        self.assertEqual((-16384,-50,50,16383), struct.unpack('<4h',playback._gain(raw)))
        playback.volume = 0
        self.assertEqual(bytes(8), playback._gain(raw))

    def test_base_stop_is_prompt_and_old_drive_cannot_overtake_stop(self):
        entered, release, done = threading.Event(), threading.Event(), threading.Event()
        calls = []
        def call(method, **args):
            calls.append(method)
            if method == 'chassis.drive':
                self.assertIn('expires_wall_ms', args)
                entered.set(); release.wait(2)
            return {'moving':False}
        worker = Mock(); worker.call.side_effect = call
        gate = MotionGate()
        card = BaseDrivePlugin({}, worker, gate, lambda *args:done.set())
        card.dispatch('move', {'confirm_motion':True,'duration':-1})
        try:
            self.assertTrue(entered.wait(1))
            start = time.monotonic()
            result = card.dispatch('stop_move', {})
            self.assertLess(time.monotonic()-start,.4)
            self.assertFalse(result['terminal_confirmed'])
            self.assertTrue(card._active[1].is_set())
            self.assertIsNotNone(gate.owner)
        finally:
            release.set()
        self.assertTrue(done.wait(2))
        self.assertIn('chassis.stop',calls)
        self.assertNotIn('chassis.drive',calls[calls.index('chassis.stop'):])
        self.assertIsNone(gate.owner)

    def test_base_uses_short_control_timeout(self):
        card = BaseDrivePlugin({}, WorkerClient('http://127.0.0.1:18748',50),MotionGate())
        self.assertEqual(1,card._worker.timeout_s)

    def test_lift_and_chest_cancel_during_initial_rpc(self):
        for kind in ('lift','chest'):
            with self.subTest(kind=kind):
                entered, release, stopped, done = [threading.Event() for _ in range(4)]
                initial = 'lift.set_target' if kind == 'lift' else 'chest_panel.open'
                stop = 'lift.hold' if kind == 'lift' else 'chest_panel.stop'
                def call(method, **args):
                    if method == initial:
                        entered.set(); release.wait(2)
                    if method == stop: stopped.set()
                    return {'position':0, 'panel_state':'open_limit_reached'}
                worker=Mock();worker.call.side_effect=call
                gate=MotionGate()
                card=LiftPlugin({},worker,gate) if kind == 'lift' else ChestPanelPlugin(worker,gate)
                action,args=('set_position',{'position_m':0}) if kind=='lift' else ('open',{})
                module='lift' if kind=='lift' else 'chest_panel'
                with patch(module+'._acp_notify',side_effect=lambda *args:done.set()):
                    self.assertEqual('moving',card.dispatch(action,{**args,'confirm_motion':True})['state'])
                    try:
                        self.assertTrue(entered.wait(1))
                        start=time.monotonic()
                        card.dispatch('stop',{})
                        self.assertLess(time.monotonic()-start,.3)
                        self.assertTrue(stopped.is_set())
                    finally: release.set()
                    self.assertTrue(done.wait(2))

    def test_stop_is_prompt_while_info_blocks_on_a_vendor_rpc(self):
        """info held the same lock stop takes, across a worker timeout of 50s.

        The canvas polls info while a joint is moving, so one stalled status
        RPC used to postpone the whole stop path for as long as that RPC ran.
        Every card is measured in one pass: a per-card subTest would report
        only the first failure here, which is how three of the four stayed
        hidden.
        """
        stalling = {'lift': 'lift.status', 'chest': 'chest_panel.status',
                    'speaker': 'speaker.status', 'base': 'chassis.info'}
        latency = {}
        for kind, stalled_method in stalling.items():
            entered, release = threading.Event(), threading.Event()

            def call(method, _stalled=stalled_method, **args):
                if method == _stalled:
                    entered.set()
                    release.wait(3)
                return {'position': 0., 'alive': True, 'moving': False}

            worker = Mock()
            worker.call.side_effect = call
            worker.health.side_effect = lambda: {'ok': True}
            gate = MotionGate()
            card = {'lift': lambda: LiftPlugin({}, worker, gate),
                    'chest': lambda: ChestPanelPlugin(worker, gate),
                    'speaker': lambda: SpeakerPlugin('test', None),
                    'base': lambda: BaseDrivePlugin({}, worker, gate)}[kind]()
            if kind == 'speaker':
                card.session = 'a' * 32
            reader = None
            with (patch('interaction.android_call', side_effect=call)
                  if kind == 'speaker' else patch.object(gate, 'owner', None)):
                try:
                    reader = threading.Thread(target=card.dispatch, args=('info', {}), daemon=True)
                    reader.start()
                    self.assertTrue(entered.wait(1), kind + ' info never reached the vendor RPC')
                    started = time.monotonic()
                    self.assertIsInstance(card.dispatch('stop', {}), dict)
                    latency[kind] = time.monotonic() - started
                finally:
                    release.set()
                    if reader is not None:
                        reader.join(4)
        self.assertEqual([], [kind for kind, seconds in latency.items() if seconds >= .3],
                         'stop waited on a stalled info RPC: ' +
                         ', '.join(f'{kind}={seconds:.2f}s' for kind, seconds in latency.items()))

    def test_lift_stop_reports_a_failed_hold_rpc_instead_of_raising(self):
        """The hold RPC sits outside the try, so it escaped as a JSON-RPC error.

        chest_panel guards the same call; lift did not, and the interrupt hook
        then got -32603 instead of a card state with terminal_confirmed False.
        """
        def call(method, **args):
            if method == 'lift.hold':
                raise WorkerError('vendor_unreachable')
            return {'position': 0.}

        worker = Mock()
        worker.call.side_effect = call
        card = LiftPlugin({}, worker, MotionGate())
        card.active, card.cancelled, card.monitoring = 'cruzr_lift_test', threading.Event(), True
        result = card.dispatch('stop', {})
        self.assertEqual('error', result['state'])
        self.assertIn('vendor_unreachable', result['error'])
        self.assertEqual('cruzr_lift_test', result['action_id'])
        self.assertIs(False, result['terminal_confirmed'])
        self.assertEqual('unknown', result['physical_state'])

    def test_mic_batch_drains_available_audio_without_waiting_for_full_batch(self):
        capture=host.PcmCapture();capture.session='a'*32
        for sequence in range(3):
            capture.buffer.put({'sequence':sequence,'received_monotonic_ns':time.monotonic_ns(),
                                'stamp_ns':sequence,'pcm_b64':base64.b64encode(bytes(1024)).decode()})
        started=time.monotonic()
        result=capture.call('pull_batch',{'session':capture.session})
        self.assertLess(time.monotonic()-started,.1)
        self.assertEqual([0,1,2],[f['sequence'] for f in result['frames']])
        self.assertTrue(capture.buffer.empty())

    def test_builtin_skill_stop_does_not_block_behind_stalled_start_rpc(self):
        from cards import BuiltinSkillPlugin
        entered = threading.Event()
        release = threading.Event()
        calls = []

        def call(method, **args):
            calls.append(method)
            if method == "skills.start":
                entered.set()
                release.wait(2.0)
                return {"state": "running"}
            if method == "skills.stop":
                return {"state": "stopped"}
            if method == "skills.status":
                return {"state": "stopped"}
            return {}

        worker = Mock()
        worker.call.side_effect = call
        done = threading.Event()
        card = BuiltinSkillPlugin(
            {}, worker, "navigation", "Navigation", MotionGate(),
            lambda *a: done.set(),
        )
        started = card.dispatch("move_to", {"confirm_motion": True, "x": 0.0, "y": 0.0, "yaw": 0.0, "speed": 0.05})
        self.assertEqual("running", started["state"])
        self.assertTrue(entered.wait(1.0))

        t0 = time.monotonic()
        stopped = card.dispatch("stop", {})
        elapsed = time.monotonic() - t0
        release.set()

        self.assertLess(elapsed, 0.2)
        self.assertEqual("idle", stopped["state"])
        self.assertEqual("cancelling", stopped["physical_state"])
        self.assertTrue(done.wait(1.0))
        self.assertIn("skills.stop", calls)

    def test_canvas_card_stop_does_not_block_behind_stalled_info(self):
        from canvas_lifecycle import CanvasCard
        entered = threading.Event()
        release = threading.Event()

        def call(method, **args):
            if method == "lift.status":
                entered.set()
                release.wait(2.0)
                return {"position": 0.0}
            if method == "lift.hold":
                return {"position": 0.0}
            return {}

        worker = Mock()
        worker.call.side_effect = call
        inner = LiftPlugin({}, worker, MotionGate())
        card = CanvasCard(inner)
        # Mark started without blocking on lift.status
        card.instances.add("single")
        card.started = True
        inner.active, inner.cancelled, inner.monitoring = "cruzr_lift_canvas", threading.Event(), True

        t = threading.Thread(target=card.dispatch, args=("info", {}), daemon=True)
        t.start()
        self.assertTrue(entered.wait(1.0))

        t0 = time.monotonic()
        stopped = card.dispatch("stop", {})
        elapsed = time.monotonic() - t0
        release.set()
        t.join(1.0)

        self.assertLess(elapsed, 0.2)
        self.assertEqual("idle", stopped["state"])
        self.assertFalse(card.started)

    def test_controlled_spatial_stop_does_not_block_behind_stalled_info(self):
        from controlled_spatial import ControlledSpatial
        entered = threading.Event()
        release = threading.Event()

        def call(method, **args):
            if method == "spatial.status":
                entered.set()
                release.wait(2.0)
                return {"mapping": {"state": "MAPPING_STATE_IDLE"}, "localization": {}}
            if method == "skills.stop":
                return {"state": "stopped"}
            return {}

        worker = Mock()
        worker.call.side_effect = call
        card = ControlledSpatial({}, worker, MotionGate())
        card.started = True
        card.navigation.active = "cruzr_nav_stalled"
        card.navigation.started = True

        t = threading.Thread(target=card.dispatch, args=("info", {}), daemon=True)
        t.start()
        self.assertTrue(entered.wait(1.0))

        t0 = time.monotonic()
        stopped = card.dispatch("stop", {})
        elapsed = time.monotonic() - t0
        release.set()
        t.join(1.0)

        self.assertLess(elapsed, 0.2)
        self.assertEqual("idle", stopped["state"])
        self.assertFalse(card.started)

    def test_native_skills_stop_does_not_block_behind_stalled_status(self):
        from native_skills import NativeSkills
        entered = threading.Event()
        release = threading.Event()

        class FakeRpc:
            def call(self, endpoint, service, method, payload=None, **kw):
                if method == "ObserveWorkflowStatus":
                    entered.set()
                    release.wait(2.0)
                    return {"current": {"state": "WORKFLOW_STATE_RUNNING"}}
                if method == "StopWorkflow":
                    return {"ok": {}}
                return {}

        backend = NativeSkills(FakeRpc())
        backend.jobs["act1"] = {"action_id": "act1", "workflow_id": "wf-1", "skill": "Navigation", "state": "running"}

        t = threading.Thread(target=backend.call, args=("skills.status", {"action_id": "act1"}), daemon=True)
        t.start()
        self.assertTrue(entered.wait(1.0))

        t0 = time.monotonic()
        stopped = backend.call("skills.stop", {"action_id": "act1"})
        elapsed = time.monotonic() - t0
        release.set()
        t.join(1.0)

        self.assertLess(elapsed, 0.2)
        self.assertTrue(stopped["accepted"])

    def test_builtin_skill_reconciles_failed_workflow_persistence_and_releases_gate(self):
        from cards import BuiltinSkillPlugin
        done = threading.Event()

        def call(method, **args):
            if method == "skills.start":
                raise WorkerError("firmware_error: failed to persist workflow")
            if method == "skills.stop":
                raise WorkerError("unknown_driver_workflow")
            if method == "skills.status":
                return {"state": "failed", "error": "failed to persist workflow"}
            return {}

        worker = Mock()
        worker.call.side_effect = call
        gate = MotionGate()
        card = BuiltinSkillPlugin({}, worker, "navigation", "Navigation", gate,
                                  lambda *a: done.set())
        started = card.dispatch("move_to", {
            "confirm_motion": True, "x": 0.0, "y": 0.0, "yaw": 0.0, "speed": 0.05,
        })
        self.assertEqual("running", started["state"])
        self.assertTrue(done.wait(1.0))

        self.assertIsNone(card.active)
        self.assertIsNone(gate.owner)
        self.assertEqual("failed", card.latest["state"])
