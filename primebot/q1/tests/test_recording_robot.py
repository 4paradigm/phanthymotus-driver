import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from recording_robot import RecordingRobot, _Vendor, _catalog, _guard, _result, _upright


def resource(key, path, kind=2):
    return NS(RESOURCE_TYPE_TEACH=2, resource_type=kind, resource_key=key,
              resource_path=path, duration=12, timestamp=1234)


def header(code=0, state=1):
    return NS(header=NS(code=code), status=NS(value=state, reason=0), message="response")


class RecordingTransportTests(unittest.TestCase):
    def test_catalog_uses_vendor_key_for_selection_and_file_name_for_wire(self):
        rows = _catalog([resource("其它", "/motion/b.csv", 1),
                         resource("id-42", "/vendor/library/挥手.csv")])
        self.assertEqual(rows, [{"resource_key": "id-42", "name": "挥手.csv",
                                 "duration": 12, "timestamp": 1234}])

    def test_duplicate_keys_or_file_names_do_not_mask_an_unambiguous_motion(self):
        first = resource("a", "/first/record.csv")
        unique = resource("good", "/other/Good.csv")
        for second in (resource("a", "/second/new.csv"), resource("b", "/second/record.csv"),
                       resource("", "/second/record.csv"), resource("a", "")):
            with self.subTest(second=second):
                self.assertEqual(_catalog([first, second, unique]), _catalog([unique]))

    def test_explicit_rejection_and_uncertain_vendor_reply(self):
        self.assertIs(_result(header(state=1))["accepted"], True)
        self.assertIs(_result(header(state=400))["accepted"], True)
        self.assertIs(_result(header(state=2))["accepted"], False)
        self.assertIs(_result(header(code=-1, state=1))["accepted"], False)
        self.assertIsNone(_result(header(state=4))["accepted"])
        self.assertIsNone(_result(header(state=0))["accepted"])

    def test_guard_rejects_missing_stale_disagreeing_or_nonstanding_telemetry(self):
        info = NS(current_action=NS(value=201), status=NS(value=100), switch_ready=True)
        common = NS(action_info=info, is_moving=False, is_fallen=False, lift_state=NS(is_lifted=False))
        native, orientation = (2, common), {"torso": (2, True)}
        _guard(info, native, orientation, 2.2)
        for state, pose in ((None, orientation), ((1, common), orientation), (native, {}),
                            (native, {"imu": (2, False), "torso": (2, True)})):
            with self.subTest(state=state, pose=pose), self.assertRaises(ValueError):
                _guard(info, state, pose, 2.2)
        other = NS(current_action=NS(value=1005), status=NS(value=100))
        with self.assertRaises(ValueError):
            _guard(other, native, orientation, 2.2)
        common.is_moving = True
        with self.assertRaises(ValueError):
            _guard(info, native, orientation, 2.2)
        self.assertIsNone(_upright(NS(w=0, x=0, y=0, z=0)))
        self.assertIs(_upright(NS(w=0.707, x=0.707, y=0, z=0)), False)

    def test_stale_key_and_unconfirmed_dispatch_never_call_play(self):
        vendor = object.__new__(_Vendor)
        req = NS(token=NS(), START_PLAY=1, STOP_PLAY=2)
        vendor._request = Mock(return_value=req)
        vendor._rpc = Mock()
        vendor.ready = Mock()
        vendor.catalog = Mock(return_value=_catalog([resource("key", "/robot/示教.csv")]))
        channel = Mock()
        channel.poll.return_value = False
        deadline = time.monotonic() + 2
        with self.assertRaises(ValueError):
            vendor.execute("play", "stale", deadline, channel)
        vendor.ready.assert_not_called()
        channel.send.assert_not_called()
        with self.assertRaises(TimeoutError):
            vendor.execute("play", "key", deadline, channel)
        self.assertEqual(req.resource_name, "示教.csv")
        channel.send.assert_called_once_with(("ready", "示教.csv"))
        vendor._rpc.assert_not_called()

    def test_stop_only_addresses_this_cards_dispatched_file(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        self.assertIs(robot.stop_playback("other")["accepted"], False)
        robot._connect.assert_not_called()

    def test_lost_reply_after_dispatch_is_unknown_and_not_retried(self):
        robot = RecordingRobot(0)
        channel = Mock()
        robot._channel = channel
        robot._connect = Mock()
        channel.recv.side_effect = [("ready", "挥手.csv"), EOFError("DDS worker exited")]
        reply = robot.play_recording("id")
        self.assertIsNone(reply["accepted"])
        self.assertEqual(robot._play_target, ("id", "挥手.csv"))
        self.assertEqual(channel.send.call_count, 2)
        self.assertEqual(channel.send.call_args.args, ("dispatch",))
        self.assertIs(robot.stop_playback("different")["accepted"], False)


if __name__ == "__main__":
    unittest.main()
