"""PGIA V3.4 RTU frames, using only a simulated serial port."""

import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from dobot.cra.pgia import PGIA, PGIAError


PORT = '/dev/simulated-pgia'


class FakeSerial:
    def __init__(self):
        self.writes = []
        self.rx = b''
        self.reply = b''
        self.closed = False
        self.chunk_size = 8
        self.timeouts = []

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, request):
        self.writes.append(request)
        self.rx = self.reply
        return len(request)

    def read(self, size):
        self.timeouts.append(self.timeout)
        size = min(size, self.chunk_size)
        chunk, self.rx = self.rx[:size], self.rx[size:]
        return chunk

    def close(self):
        self.closed = True


class PGIATest(unittest.TestCase):
    def setUp(self):
        self.bus = FakeSerial()
        self.factory = Mock(return_value=self.bus)
        serial = SimpleNamespace(Serial=self.factory)
        modules = patch.dict(sys.modules, serial=serial)
        modules.start()
        self.addCleanup(modules.stop)
        self.driver = PGIA(PORT, 1, 115200, '8N1', 0.25)
        self.addCleanup(self.driver.close)

    def test_explicit_exclusive_open_and_idempotent_close(self):
        with self.assertRaisesRegex(PGIAError, 'closed'):
            self.driver.read(0x0200)
        self.factory.assert_not_called()
        self.driver.open()
        self.driver.open()
        self.factory.assert_called_once_with(
            port=PORT, baudrate=115200, bytesize=8, parity='N', stopbits=1,
            timeout=0.25, write_timeout=0.25, exclusive=True,
        )
        self.assertEqual(self.bus.writes, [])
        self.driver.close()
        self.driver.close()
        self.assertTrue(self.bus.closed)

    def test_pyserial_optional_until_open_and_errors_redacted(self):
        with patch.dict(sys.modules, serial=None):
            with self.assertRaisesRegex(PGIAError, 'pyserial'):
                PGIA(PORT, 1, 115200, '8N1', 0.25).open()
        self.factory.side_effect = OSError(PORT)
        with self.assertRaises(PGIAError) as error:
            self.driver.open()
        self.assertNotIn(PORT, str(error.exception))
        self.assertEqual(self.bus.writes, [])

    def test_reject_broadcast_bad_framing_and_unbounded_timeout(self):
        for station in (0, False, True, 248, 1.0):
            with self.assertRaises(PGIAError):
                PGIA(PORT, station, 115200, '8N1', 0.25)
        for timeout in (0, -1, None, True, float('inf'), float('nan')):
            with self.assertRaises(PGIAError):
                PGIA(PORT, 1, 115200, '8N1', timeout)
        with self.assertRaises(PGIAError):
            PGIA(PORT, 1, 115200, '8N2', 0.25)
        self.factory.assert_not_called()

    def test_single_register_reads_and_fragmented_response(self):
        self.driver.open()
        self.bus.chunk_size = 1
        self.bus.reply = bytes.fromhex('01 03 02 00 02 39 85')
        self.assertEqual(self.driver.read(0x0201), 2)
        self.assertEqual(self.bus.writes, [bytes.fromhex('01 03 02 01 00 01 D4 72')])
        self.assertEqual(len(self.bus.timeouts), 7)
        self.assertTrue(all(0 < t <= 0.25 for t in self.bus.timeouts))
        self.assertEqual(self.bus.timeouts, sorted(self.bus.timeouts, reverse=True))
        self.bus.reply = bytes.fromhex('01 03 02 AB CD 06 E1')
        for address in (0x0101, 0x0103, 0x0104, 0x0200, 0x0202, 0x0205, 0x0301):
            self.assertEqual(self.driver.read(address), 0xABCD)
            self.assertEqual(self.bus.writes[-1][:6], b'\x01\x03' + address.to_bytes(2, 'big') + b'\x00\x01')

    def test_configured_station_and_parity(self):
        for parity in ('E', 'O'):
            driver = PGIA(PORT, 247, 9600, f'8{parity}1', 0.5)
            driver.open()
            self.assertEqual(self.factory.call_args.kwargs['parity'], parity)
            self.bus.reply = bytes.fromhex('F7 03 02 03 E8 70 EF')
            self.assertEqual(driver.read(0x0202), 1000)
            self.assertEqual(self.bus.writes[-1], bytes.fromhex('F7 03 02 02 00 01 30 E4'))
            driver.close()

    def test_single_register_writes_and_limits(self):
        self.driver.open()
        for address, value, echo in (
            (0x0101, 20, '010601010014D9F9'), (0x0101, 100, '010601010064D81D'),
            (0x0104, 1, '0106010400010837'), (0x0104, 100, '010601040064C81C'),
            (0x0103, 0, '0106010300007836'), (0x0103, 1000, '0106010303E87888'),
        ):
            self.bus.reply = bytes.fromhex(echo)
            self.assertIsNone(self.driver.write(address, value))
            self.assertEqual(self.bus.writes[-1], self.bus.reply)
        self.assertEqual(len(self.bus.writes), 6)

    def test_no_initialization_alarm_clear_or_invalid_writes(self):
        self.driver.open()
        for address in (0x0100, 0x0102, 0x0200, 0x0205, 0x0301, 0xFFFF, 259.0, True):
            with self.assertRaises(PGIAError):
                self.driver.write(address, 30)
        for address, invalid in ((0x0101, [19, 101]), (0x0104, [0, 101]), (0x0103, [-1, 1001])):
            for value in invalid + [True, False, 30.0, '30', None]:
                with self.assertRaises(PGIAError):
                    self.driver.write(address, value)
        with self.assertRaises(PGIAError):
            self.driver.read(0x0203)
        self.assertEqual(self.bus.writes, [])

    def test_fail_closed_on_corrupt_or_unexpected_frames(self):
        for reply, reason in (
            ('', 'timeout'), ('01030200', 'incomplete'), ('01030200023985FF', 'length'),
            ('01030200028539', 'CRC'), ('02030200027D85', 'station'), ('010402000238F1', 'function'),
            ('0103040002D984', 'byte count'), ('018302C0F1', 'exception 0x02'), ('0183020000', 'CRC'),
        ):
            with self.subTest(reply=reply):
                self.bus.rx = b''
                self.bus.closed = False
                self.bus.reply = bytes.fromhex(reply)
                self.driver.open()
                with self.assertRaisesRegex(PGIAError, reason):
                    self.driver.read(0x0201)
                self.assertTrue(self.bus.closed)
                with self.assertRaisesRegex(PGIAError, 'closed'):
                    self.driver.read(0x0201)

    def test_never_replay_uncertain_write(self):
        for reply, reason in (
            ('010601030002F9F7', 'acknowledgement'), ('0106010400010837', 'acknowledgement'),
            ('0186030261', 'exception 0x03'), ('', 'timeout'),
        ):
            with self.subTest(reply=reply):
                self.bus.writes.clear()
                self.bus.reply = bytes.fromhex(reply)
                self.driver.open()
                with self.assertRaisesRegex(PGIAError, reason):
                    self.driver.write(0x0103, 1)
                with self.assertRaisesRegex(PGIAError, 'closed'):
                    self.driver.write(0x0103, 1)
                self.assertEqual(self.bus.writes, [bytes.fromhex('01 06 01 03 00 01 B9 F6')])

    def test_unexpected_traffic_blocks_writes(self):
        self.driver.open()
        self.bus.rx = b'\x01'
        with self.assertRaisesRegex(PGIAError, 'before request'):
            self.driver.write(0x0103, 1000)
        self.assertEqual(self.bus.writes, [])

    def test_late_valid_reply_cannot_satisfy_the_request(self):
        self.driver.open()
        self.bus.reply = bytes.fromhex('01 03 02 00 02 39 85')
        # Header received after 200 ms, payload another 100 ms later.
        with patch('dobot.cra.pgia.time.monotonic', side_effect=[0, 0, 0.2, 0.2, 0.3]):
            with self.assertRaisesRegex(PGIAError, 'timeout'):
                self.driver.read(0x0201)
        self.assertTrue(self.bus.closed)
        self.assertAlmostEqual(self.bus.timeouts[-1], 0.05)

    def test_serial_exceptions_and_short_write_do_not_retry(self):
        for result in (3, OSError(PORT)):
            self.bus.write = Mock(side_effect=[result])
            self.driver.open()
            with self.assertRaises(PGIAError) as error:
                self.driver.write(0x0103, 1000)
            self.assertNotIn(PORT, str(error.exception))
            self.bus.write.assert_called_once()
            self.assertTrue(self.bus.closed)
