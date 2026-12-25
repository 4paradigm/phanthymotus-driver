"""Unit tests for the simplified one-shot BootRemote delegating to ChassisCoordinator."""
from pathlib import Path
import sys
import tempfile
import threading
import types
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from boot_remote import BootRemote
from controlled_spatial import SpatialStore
from spatial_client import NavigationStateUnavailable


def _make_bundle(store, *, enabled=False, boot=None, blocked=False, mapping=False):
    boot_data = boot or {
        'state': 'complete',
        'boot_id': str(uuid4()),
        'launch_ownership': 'service',
        'initialization_requested': True,
        'initialization_accepted': True,
        'boot_pause_confirmed': True,
        'initial_control_mode': 3,
        'age_s': 0.1,
        'ready_age_s': 5.0,
        'g12_owner': '/joy_node',
        'g12_age_s': 0.05,
        'g12_neutral': True,
    }
    state = types.SimpleNamespace(
        snapshot=lambda: {'controller_boot': dict(boot_data)},
        confirmed_enable=lambda: enabled,
    )
    bundle = types.SimpleNamespace(
        tracker=types.SimpleNamespace(lock=threading.RLock(), _active={}),
        ros1=types.SimpleNamespace(connection=(True, 1)),
        state=state,
        sensors=types.SimpleNamespace(require_profile=lambda: None),
        spatial=types.SimpleNamespace(
            store=store,
            boot_handoff_blocked=lambda: blocked,
            mapping_active=lambda: mapping,
        ),
        chassis=types.SimpleNamespace(enable_remote_for_boot=Mock(return_value={'state': 'ready'})),
        _transition=None,
    )
    return bundle, boot_data


class BootRemoteTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.store = SpatialStore(Path(self.tmp.name) / 'state.db')
        self.addCleanup(self.store.close)
        self.host_boot_id = str(uuid4())
        self.boot_patch = patch.object(Path, 'read_text', return_value=self.host_boot_id + '\n')
        self.boot_patch.start()
        self.addCleanup(self.boot_patch.stop)

    def test_disabled_by_default_and_rejects_non_bool(self):
        bundle, _ = _make_bundle(self.store)
        br = BootRemote(bundle, enabled=False)
        self.assertEqual(br.info()['state'], 'disabled')
        self.assertTrue(br.attempt())
        bundle.chassis.enable_remote_for_boot.assert_not_called()
        with self.assertRaises(ValueError):
            BootRemote(bundle, enabled='yes')

    def test_one_shot_host_boot_permit_prevents_container_restart_replay(self):
        bundle, _ = _make_bundle(self.store)
        first = BootRemote(bundle, enabled=True)
        self.assertTrue(first.enrolled)
        self.assertTrue(first.attempt())
        self.assertEqual(first.info()['state'], 'ready')
        bundle.chassis.enable_remote_for_boot.assert_called_once_with()

        # Simulated container restart on the same host boot must skip without enabling.
        bundle.chassis.enable_remote_for_boot.reset_mock()
        second = BootRemote(bundle, enabled=True)
        self.assertFalse(second.enrolled)
        self.assertEqual(second.info()['reason'], 'driver_already_started_this_host_boot')
        self.assertTrue(second.attempt())
        bundle.chassis.enable_remote_for_boot.assert_not_called()

    def test_skips_if_controller_already_enabled_or_window_expired(self):
        bundle, _ = _make_bundle(self.store, enabled=True)
        br = BootRemote(bundle, enabled=True)
        self.assertTrue(br.attempt())
        self.assertEqual(br.info()['state'], 'skipped')
        self.assertEqual(br.info()['reason'], 'boot_remote_requires_confirmed_initial_pause')
        bundle.chassis.enable_remote_for_boot.assert_not_called()

        store2 = SpatialStore(Path(self.tmp.name) / 'state2.db')
        self.addCleanup(store2.close)
        bundle2, boot2 = _make_bundle(store2, enabled=False)
        boot2['ready_age_s'] = BootRemote.WINDOW_S + 20.0
        br2 = BootRemote(bundle2, enabled=True)
        self.assertTrue(br2.attempt())
        self.assertEqual(br2.info()['state'], 'skipped')
        bundle2.chassis.enable_remote_for_boot.assert_not_called()

    def test_waits_for_neutral_g12_and_reports_error_without_retry(self):
        bundle, boot = _make_bundle(self.store, enabled=False)
        boot['g12_neutral'] = False
        br = BootRemote(bundle, enabled=True)
        self.assertFalse(br.attempt())
        self.assertEqual(br.info()['stage'], 'waiting_for_verified_neutral_g12')
        bundle.chassis.enable_remote_for_boot.assert_not_called()

        boot['g12_neutral'] = True
        bundle.chassis.enable_remote_for_boot.side_effect = RuntimeError('chassis_driver_disabled_press_reset')
        self.assertTrue(br.attempt())
        self.assertEqual(br.info()['state'], 'error')
        self.assertIn('chassis_driver_disabled_press_reset', br.info()['error'])
        self.assertIs(br.info()['automatic_retry'], False)

    def test_waits_for_chassis_websocket_before_claiming_boot_permit(self):
        bundle, _ = _make_bundle(self.store, enabled=False)
        observe = Mock(side_effect=[
            NavigationStateUnavailable(('agvState', 'state'), 'connection'),
            {'agvState': {}, 'state': {}},
        ])
        bundle.spatial.client = types.SimpleNamespace(observe=observe)
        br = BootRemote(bundle, enabled=True)

        self.assertFalse(br.attempt())
        self.assertEqual(br.info()['state'], 'waiting')
        self.assertEqual(br.info()['stage'], 'waiting_for_chassis_feedback')
        bundle.chassis.enable_remote_for_boot.assert_not_called()

        self.assertTrue(br.attempt())
        self.assertEqual(br.info()['state'], 'ready')
        bundle.chassis.enable_remote_for_boot.assert_called_once_with()
        self.assertEqual(observe.call_count, 2)

    def test_transient_block_does_not_consume_boot_permit(self):
        bundle, boot = _make_bundle(self.store, enabled=False)
        boot['g12_source_configured'] = False
        br = BootRemote(bundle, enabled=True)
        self.assertFalse(br.attempt())
        self.assertEqual(br.info()['stage'], 'waiting_for_g12_source_unconfigured')
        boot['g12_source_configured'] = True
        bundle._transition = {'action': 'prepare_chassis'}
        self.assertFalse(br.attempt())
        self.assertEqual(br.info()['stage'], 'waiting_for_transition')
        bundle._transition = None
        self.assertTrue(br.attempt())
        self.assertEqual(br.info()['state'], 'ready')
        bundle.chassis.enable_remote_for_boot.assert_called_once_with()

    def test_waits_through_transient_transition_and_slow_chassis_boot(self):
        bundle, boot = _make_bundle(self.store, enabled=False)
        boot['ready_age_s'] = 90.0
        bundle._transition = {'action': 'prepare_chassis'}
        bundle.tracker._active = {'head': ('h1', 'head_servo')}
        bundle.spatial.boot_handoff_blocked = lambda: True
        bundle.spatial.preparation_recoverable = lambda: True
        br = BootRemote(bundle, enabled=True)

        self.assertFalse(br.attempt())
        self.assertEqual(br.info()['state'], 'waiting')
        self.assertEqual(br.info()['stage'], 'waiting_for_transition')
        bundle.chassis.enable_remote_for_boot.assert_not_called()

        bundle._transition = None
        self.assertTrue(br.attempt())
        self.assertEqual(br.info()['state'], 'ready')
        bundle.chassis.enable_remote_for_boot.assert_called_once_with()


if __name__ == '__main__':
    unittest.main()
