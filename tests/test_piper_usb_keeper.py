"""USB keeper regressions: one receiver per adapter, handover without closes."""
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agilex.piper import usb_keeper
from agilex.piper import mac_can

SERIAL_A = '002E00324648570A20303731'
SERIAL_B = '002F00334648570920303731'
ENTRY_A = ('1-2.2.1.2', 1, 33)
ENTRY_B = ('1-2.2.1.3', 1, 34)


class FakeBus:
    instances = []

    def __init__(self, *args, **kwargs):
        self.serial = kwargs.get('channel')
        self.shutdowns = 0
        self.receives = 0
        FakeBus.instances.append(self)

    def recv(self, timeout):
        self.receives += 1
        time.sleep(0.01)
        return None

    def shutdown(self):
        self.shutdowns += 1


class KeeperTests(unittest.TestCase):
    def setUp(self):
        FakeBus.instances = []
        self.keeper = usb_keeper.UsbKeeper()
        self._modules = patch.object(usb_keeper, 'open_receiver',
                                     side_effect=lambda serial, bus, address: FakeBus(channel=serial))
        self._modules.start()
        self.addCleanup(self._modules.stop)
        self.addCleanup(self.keeper.stop)

    def scan_with(self, adapters):
        with patch.object(usb_keeper, 'linux_adapters', return_value=adapters):
            self.keeper._scan(time.monotonic())

    def test_scan_opens_each_visible_adapter_once_and_never_reopens(self):
        self.scan_with({SERIAL_A: ENTRY_A, SERIAL_B: ENTRY_B})
        self.scan_with({SERIAL_A: ENTRY_A, SERIAL_B: ENTRY_B})
        self.assertEqual(len(FakeBus.instances), 2)
        held = self.keeper._held
        self.assertEqual(set(held), {SERIAL_A, SERIAL_B})
        self.assertEqual(held[SERIAL_A].entry, ENTRY_A)

    def test_acquire_hands_over_held_handle_without_reopening(self):
        self.scan_with({SERIAL_A: ENTRY_A})
        handle = self.keeper.acquire(SERIAL_A)
        self.assertIs(handle, FakeBus.instances[0])
        self.assertTrue(self.keeper._held[SERIAL_A].paused.is_set())
        self.keeper.release(SERIAL_A)
        self.assertFalse(self.keeper._held[SERIAL_A].paused.is_set())
        self.assertEqual(len(FakeBus.instances), 1)

    def test_double_acquire_is_rejected(self):
        self.scan_with({SERIAL_A: ENTRY_A})
        self.keeper.acquire(SERIAL_A)
        with self.assertRaisesRegex(RuntimeError, '已被本进程'):
            self.keeper.acquire(SERIAL_A)

    def test_acquire_opens_unseen_adapter_synchronously(self):
        with patch.object(usb_keeper, 'linux_adapters', return_value={SERIAL_B: ENTRY_B}):
            handle = self.keeper.acquire(SERIAL_B)
        self.assertIs(handle, FakeBus.instances[0])
        self.keeper.release(SERIAL_B)

    def test_acquire_invisible_adapter_raises_without_touching_usb(self):
        with patch.object(usb_keeper, 'linux_adapters', return_value={}):
            with self.assertRaisesRegex(RuntimeError, '不可见'):
                self.keeper.acquire(SERIAL_A)
        self.assertEqual(FakeBus.instances, [])

    def test_vanished_adapter_is_dropped_and_reopened_on_return(self):
        self.scan_with({SERIAL_A: ENTRY_A})
        self.scan_with({})
        self.assertEqual(self.keeper._held, {})
        self.assertEqual(FakeBus.instances[0].shutdowns, 1)
        self.scan_with({SERIAL_A: ENTRY_A})
        self.assertEqual(len(FakeBus.instances), 2)
        self.assertIs(self.keeper.acquire(SERIAL_A), FakeBus.instances[1])

    def test_reenumeration_drops_and_reopens(self):
        self.scan_with({SERIAL_A: ENTRY_A})
        self.scan_with({SERIAL_A: ('1-2.2.1.4', 1, 40)})
        self.assertEqual(FakeBus.instances[0].shutdowns, 1)
        self.assertEqual(len(FakeBus.instances), 2)
        self.assertEqual(self.keeper._held[SERIAL_A].entry, ('1-2.2.1.4', 1, 40))

    def test_open_failure_backs_off_then_retries(self):
        original = FakeBus.__init__
        calls = []

        def flaky(bus, *args, **kwargs):
            calls.append(kwargs.get('channel'))
            if len(calls) == 1:
                raise RuntimeError('cannot find device')
            original(bus, *args, **kwargs)

        with patch.object(FakeBus, '__init__', flaky):
            self.scan_with({SERIAL_A: ENTRY_A})
            self.assertEqual(self.keeper._held, {})
            self.scan_with({SERIAL_A: ENTRY_A})  # inside the backoff window
            self.assertEqual(len(FakeBus.instances), 0)
        self.keeper._failures.clear()
        self.scan_with({SERIAL_A: ENTRY_A})
        self.assertIn(SERIAL_A, self.keeper._held)

    def test_health_reports_ports_and_diagnostic_fields(self):
        self.scan_with({SERIAL_A: ENTRY_A})
        with patch.object(usb_keeper, 'adapter_diagnostics',
                          return_value={'sw_version': 2, 'adapter_state': 'error-active',
                                        'rxerr': 0, 'txerr': 0}):
            report = self.keeper.health()
        self.assertEqual(report[SERIAL_A]['port'], ENTRY_A[0])
        self.assertFalse(report[SERIAL_A]['in_use'])
        self.assertEqual(report[SERIAL_A]['adapter_state'], 'error-active')
        self.keeper.acquire(SERIAL_A)
        with patch.object(usb_keeper, 'adapter_diagnostics', side_effect=AssertionError('probe while in use')):
            report = self.keeper.health()
        self.assertTrue(report[SERIAL_A]['in_use'])
        self.assertNotIn('adapter_state', report[SERIAL_A])
        self.keeper.release(SERIAL_A)


class FakeKeeper:
    def __init__(self):
        self.acquired = []
        self.released = []
        self.handle = object()

    def acquire(self, serial):
        self.acquired.append(serial)
        return self.handle

    def release(self, serial):
        self.released.append(serial)


class PortBase:
    from enum import IntEnum

    class CAN_STATUS(IntEnum):
        INIT_CAN_BUS_IS_EXIST = 1
        INIT_CAN_BUS_OPENED_SUCCESS = 2
        CLOSE_CAN_BUS_CONNECT_SHUT_DOWN = 6

    def __init__(self, **kwargs):
        self.recv_bus = self.send_bus = None
        self.callback_function = kwargs["callback_function"]

    def SendCanMessage(self, *args):
        return self.CAN_STATUS.SEND_MESSAGE_SUCCESS


class LinuxPortKeeperTests(unittest.TestCase):
    def transport(self, callback):
        usb_ns = SimpleNamespace(util=SimpleNamespace(dispose_resources=lambda device: None),
                                 backend=SimpleNamespace(), core=SimpleNamespace())
        modules = {"can": SimpleNamespace(), "libusb_package": SimpleNamespace(),
                   "usb": usb_ns, "usb.util": usb_ns.util, "usb.backend": usb_ns.backend,
                   "usb.backend.libusb1": SimpleNamespace(), "usb.core": usb_ns.core,
                   "piper_sdk.hardware_port": SimpleNamespace(C_STD_CAN=PortBase)}
        with patch.dict(sys.modules, modules), patch.object(mac_can, "_configured", True), \
                patch.object(mac_can.platform, "system", return_value="Linux"):
            return mac_can.port(callback, 0, serial=SERIAL_A)

    def test_init_adopts_held_handle_and_close_returns_it_to_the_keeper(self):
        keeper = FakeKeeper()
        adapter = None
        with patch('agilex.piper.usb_keeper.active', return_value=keeper):
            adapter = self.transport(lambda frame: None)
            status = adapter.Init()
            self.assertEqual(status, PortBase.CAN_STATUS.INIT_CAN_BUS_OPENED_SUCCESS)
            self.assertIs(adapter.recv_bus, keeper.handle)
            self.assertEqual(keeper.acquired, [SERIAL_A])
            adapter.Close()
        self.assertEqual(keeper.released, [SERIAL_A])
        self.assertIsNone(adapter.recv_bus)
        self.assertEqual(adapter._keeper_serial, None)

    def test_init_without_keeper_falls_back_to_linux_address_lookup(self):
        adapter = None
        with patch('agilex.piper.usb_keeper.active', return_value=None), \
                patch.object(mac_can, 'linux_address', side_effect=RuntimeError('找不到唯一匹配')):
            adapter = self.transport(lambda frame: None)
            with self.assertRaisesRegex(RuntimeError, '找不到唯一匹配'):
                adapter.Init()
        self.assertIsNone(adapter.recv_bus)


if __name__ == "__main__":
    unittest.main()
