import json
import sys
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from imu_source import FULL_IMU, TORSO_ORIENTATION
from preset_robot import action_info, common_state, reconcile_action, select_posture
from recording_robot import RecordingRobot, _Vendor, _catalog, _guard, _result


def resource(key, path, kind=2):
    return NS(RESOURCE_TYPE_TEACH=2, resource_type=kind, resource_key=key,
              resource_path=path, duration=12, timestamp=1234)


def header(code=0, state=1):
    return NS(header=NS(code=code), status=NS(value=state, reason=0), message="response")


IDLE = {"duration": 0, "is_playing": False, "resource_name": "", "finish_reason": 0, "start_time_ms": 0}
FINISHED = dict(IDLE, task_type=4, resource_name="test1", duration=15, start_time_ms=100,
                finish_time_ms=15100, finish_reason=4)


class CatalogQueryTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        clock = patch("recording_robot.time", NS(monotonic=lambda: self.now))
        clock.start()
        self.addCleanup(clock.stop)
        self.client = Mock()
        self.client.service_is_ready.return_value = True
        self.client.srv_type.Request.side_effect = lambda: NS(header=NS(header=NS()))
        self.vendor = object.__new__(_Vendor)
        self.vendor.clients = {"GetCustomMotionList": self.client}
        self.vendor._catalog_matched = False
        self.vendor.ros = NS(spin_once=self.spin_once)
        self.vendor.node = Mock()
        self.vendor.node.get_clock().now().to_msg.side_effect = lambda: self.now

    def spin_once(self, node, timeout_sec):
        self.now += timeout_sec

    @staticmethod
    def reply(code=0):
        future = Future()
        future.set_result(NS(header=header(code), motion_list=[resource("Wave", "/Wave_1234_12.csv")]))
        return future

    def test_lost_first_read_retries_with_fresh_request_then_reuses_match(self):
        lost = Future()
        self.client.call_async.side_effect = [lost, self.reply(), self.reply()]
        rows = self.vendor.catalog(2.5)
        self.assertEqual(rows[0]["resource_key"], "Wave")
        self.client.remove_pending_request.assert_called_once_with(lost)
        self.assertTrue(lost.cancelled())
        first, second = [c.args[0].header.header.stamp for c in self.client.call_async.call_args_list]
        self.assertGreaterEqual(first, 0.2)
        self.assertGreaterEqual(second - first, 0.75 + 0.2)
        self.assertEqual(self.vendor.catalog(2.5), rows)
        self.assertEqual(self.now, second)

    def test_two_lost_reads_stop_at_shared_deadline(self):
        pending = [Future(), Future()]
        self.client.call_async.side_effect = pending
        with self.assertRaises(TimeoutError):
            self.vendor.catalog(1.5)
        self.assertTrue(all(f.cancelled() for f in pending))
        self.assertEqual(self.client.call_async.call_count, 2)
        self.assertAlmostEqual(self.now, 1.5)

    def test_no_send_past_deadline_and_no_retry_on_vendor_rejection(self):
        with self.assertRaises(TimeoutError):
            self.vendor.catalog(0.1)
        self.client.call_async.assert_not_called()
        self.client.call_async.return_value = self.reply(code=1)
        with self.assertRaisesRegex(RuntimeError, "response"):
            self.vendor.catalog(2.5)
        self.client.call_async.assert_called_once()

    def test_retry_verifying_a_delete_never_reissues_the_write(self):
        self.vendor.clients["DeleteResource"] = Mock()
        self.vendor._write = Mock(return_value=NS(header=header(), deleted_files=["Wave"], failed_files=[]))
        self.client.call_async.side_effect = [self.reply(), Future(), Future()]
        target = {"resource_key": "Wave"}
        with self.assertRaises(TimeoutError):
            self.vendor.execute("delete", target, 2.0, Mock())
        self.vendor._write.assert_called_once()
        self.assertEqual(self.client.call_async.call_count, 3)


class RecordingTransportTests(unittest.TestCase):
    def test_catalog_keeps_resource_key_separate_from_file_name(self):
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
        def info_msg(mode=201):
            return NS(current_action=NS(value=mode), action_desc="", status=NS(value=100),
                      switch_ready=True, source="")

        def state_msg(mode=201, player=0, moving=False):
            return NS(action_info=info_msg(mode), is_moving=moving, is_fallen=False,
                      lift_state=NS(is_lifted=False), task_info=NS(task_id=0),
                      motion_status=NS(player_state=NS(value=player), motion="", current_steps=0))

        def torso(upright=True):
            q = NS(w=1, x=0, y=0, z=0) if upright else NS(w=0.707, x=0.707, y=0, z=0)
            return NS(pose=NS(pose=NS(orientation=q)))

        def check(mode=201, common=(2, state_msg()), imu=None, now=2.2):
            imu = {TORSO_ORIENTATION: (2, torso())} if imu is None else imu
            common = None if common is None else (common[0], common_state(common[1]))
            info = reconcile_action(action_info(info_msg(mode)), common, now)
            _guard(info, common, select_posture(imu, now))

        check()
        for kwargs in ({"common": None}, {"common": (1, state_msg())}, {"imu": {}},
                       {"imu": {TORSO_ORIENTATION: (2, torso(False))}},
                       {"mode": 1012, "common": (2, state_msg(1012))},
                       {"common": (2, state_msg(1005))},
                       # The legs can be stationary while an upper-body preset still plays.
                       {"common": (2, state_msg(player=2))},
                       {"common": (2, state_msg(moving=True))}):
            with self.subTest(**{k: str(v) for k, v in kwargs.items()}), self.assertRaises(ValueError):
                check(**kwargs)
        # A full IMU that reads tilted wins over an upright torso estimate.
        bad_imu = NS(orientation_covariance=[0], orientation=NS(w=0.707, x=0.707, y=0, z=0))
        with self.assertRaises(ValueError):
            check(imu={FULL_IMU: (2, bad_imu), TORSO_ORIENTATION: (2, torso())})

    def test_stale_key_and_unconfirmed_dispatch_never_call_play(self):
        vendor = object.__new__(_Vendor)
        req = NS(token=NS(), START_PLAY=1, STOP_PLAY=2)
        vendor._request = Mock(return_value=req)
        vendor._rpc = Mock()
        vendor.ready = Mock()
        vendor.catalog = Mock(return_value=_catalog([resource("key", "/robot/示教.csv")]))
        vendor.playback_info = Mock(return_value=IDLE)
        channel = Mock()
        channel.poll.return_value = False
        deadline = time.monotonic() + 2
        with self.assertRaises(ValueError):
            vendor.execute("play", "stale", deadline, channel)
        vendor.ready.assert_not_called()
        channel.send.assert_not_called()
        with self.assertRaises(TimeoutError):
            vendor.execute("play", "key", deadline, channel)
        self.assertEqual(req.resource_name, "key")
        channel.send.assert_called_once_with(("ready", "key"))
        vendor._rpc.assert_not_called()

    def test_play_and_stop_send_the_resource_key_even_for_timestamped_files(self):
        vendor = object.__new__(_Vendor)
        vendor.catalog = Mock(return_value=_catalog([resource("test1", "/motions/test1_1234_12.csv")]))
        vendor.playback_info = Mock(return_value=FINISHED)
        vendor.ready = Mock()
        vendor._request = Mock(side_effect=lambda *_: NS(token=NS(), START_PLAY=1, STOP_PLAY=2))
        vendor._write = Mock(return_value=NS(header=header()))
        for action, op in (("play", 1), ("stop", 2)):
            with self.subTest(action=action):
                result = vendor.execute(action, "test1", time.monotonic() + 2, Mock())
                if action == "play":
                    self.assertEqual(result["_playback_after_ms"], FINISHED["finish_time_ms"])
                else:
                    self.assertNotIn("_playback_after_ms", result)
                service, req, target = vendor._write.call_args.args[:3]
                self.assertEqual((service, req.operation_type, req.resource_type), ("PlayCustomMotion", op, 2))
                self.assertEqual((req.resource_name, target), ("test1", "test1"))
        vendor.catalog.assert_called_once()
        vendor.playback_info.assert_called_once()
        vendor.ready.assert_called_once()

    def test_playback_query_uses_task_four_and_never_writes(self):
        vendor = object.__new__(_Vendor)
        req = NS(task_type=NS(TASK_PLAY_CUS_MOTION=4))
        vendor._request = Mock(return_value=req)
        vendor._rpc = Mock(return_value=NS(header=header(), data=json.dumps(FINISHED)))
        vendor._write = Mock()
        deadline = time.monotonic() + 1
        self.assertEqual(vendor.execute("playback_info", None, deadline, Mock()), FINISHED)
        vendor._rpc.assert_called_once_with("GetTaskInfo", req, deadline)
        self.assertEqual(req.task_type.task_type, 4)
        with self.assertRaises(ValueError):
            vendor.execute("unexpected", None, deadline, Mock())
        vendor._write.assert_not_called()

    def test_play_requires_valid_idle_or_previous_terminal_state(self):
        vendor = object.__new__(_Vendor)
        vendor.catalog = Mock(return_value=_catalog([resource("test1", "/motions/test1.csv")]))
        req = NS(token=NS(), START_PLAY=1, task_type=NS(TASK_PLAY_CUS_MOTION=4))
        vendor._request = Mock(return_value=req)
        vendor._rpc = Mock()
        vendor._write = Mock(return_value=NS(header=header()))
        vendor.ready = Mock()
        for data in ([], {}, dict(IDLE, task_type=3), dict(IDLE, is_playing=0),
                     dict(IDLE, start_time_ms=False), dict(IDLE, finish_time_ms="123"),
                     dict(IDLE, is_playing=True), dict(IDLE, resource_name="other")):
            vendor._rpc.return_value = NS(header=header(), data=json.dumps(data))
            with self.subTest(data=data), self.assertRaises(ValueError):
                vendor.execute("play", "test1", time.monotonic() + 2, Mock())
        vendor._rpc.return_value = NS(header=header(code=1), data=json.dumps(IDLE))
        with self.assertRaises(RuntimeError):
            vendor.execute("play", "test1", time.monotonic() + 2, Mock())
        vendor._write.assert_not_called()
        vendor._rpc.return_value = NS(header=header(), data=json.dumps(IDLE))
        result = vendor.execute("play", "test1", time.monotonic() + 2, Mock())
        self.assertEqual(result["_playback_after_ms"], 0)
        vendor._write.assert_called_once()

    def test_busy_or_failed_status_query_preserves_worker_and_stop_target(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        robot._play_key = "test1"
        channel = robot._channel = Mock()
        channel.recv.side_effect = [("error", "timeout"), ("result", FINISHED),
                                    ("ready", "test1"), ("result", {"accepted": True})]
        with robot._lock:
            self.assertIsNone(robot.playback_info())
        channel.send.assert_not_called()
        before = time.monotonic()
        self.assertIsNone(robot.playback_info())
        self.assertLessEqual(channel.send.call_args.args[0][2], before + 0.4)
        self.assertEqual(robot.playback_info(), FINISHED)
        channel.close.assert_not_called()
        self.assertTrue(robot.stop_playback("test1")["accepted"])

    def test_list_waits_for_a_playback_poll_within_its_original_deadline(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        robot._lock = Mock()
        channel = robot._channel = Mock()
        rows = [{"resource_key": "Wave"}]
        channel.recv.return_value = ("result", rows)
        with patch("recording_robot.time.monotonic", return_value=10.0) as clock:
            def finish_poll(timeout):
                self.assertGreaterEqual(timeout, 0.3)
                self.assertLessEqual(timeout, 0.7)
                clock.return_value += 0.3
                return True

            robot._lock.acquire.side_effect = finish_poll
            self.assertEqual(robot.list_recordings(), rows)
        channel.send.assert_called_once_with(("list", None, 12.5))
        robot._lock.release.assert_called_once_with()

    def test_list_lock_timeout_keeps_worker_and_writes_do_not_queue(self):
        robot = RecordingRobot(0, timeout=0.15)
        robot._lock = Mock()
        robot._lock.acquire.return_value = False
        robot._connect = Mock()
        channel = robot._channel = Mock()
        with self.assertRaisesRegex(RuntimeError, "still in progress"):
            robot.list_recordings()
        robot._lock.acquire.assert_called_once_with(timeout=0.15)
        self.assertFalse(robot.play_recording("Wave")["accepted"])
        robot._lock.acquire.assert_called_with(timeout=0)
        robot._connect.assert_not_called()
        channel.send.assert_not_called()
        channel.close.assert_not_called()
        robot._lock.release.assert_not_called()

    def test_list_reuses_worker_after_read_timeout_but_disconnects_on_lost_ipc(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        channel = robot._channel = Mock()
        channel.recv.side_effect = [("error", "The Q1 service timed out."), ("result", []), EOFError()]
        with self.assertRaisesRegex(RuntimeError, "The Q1 service timed out"):
            robot.list_recordings()
        self.assertLessEqual(channel.send.call_args.args[0][2], time.monotonic() + 2.5)
        self.assertEqual(robot.list_recordings(), [])
        channel.close.assert_not_called()
        with self.assertRaises(RuntimeError):
            robot.list_recordings()
        channel.close.assert_called_once()

    def test_list_never_dispatches_or_keeps_a_failed_worker(self):
        for packet in (("ready", "Wave"), ("fatal", "DDS initialization failed")):
            with self.subTest(packet=packet):
                robot = RecordingRobot(0)
                robot._connect = Mock()
                channel = robot._channel = Mock()
                channel.recv.return_value = packet
                with self.assertRaises(RuntimeError):
                    robot.list_recordings()
                self.assertEqual(channel.send.call_count, 1)
                channel.close.assert_called_once()

    def test_unavailable_preflight_leaves_dds_discovery_running_without_dispatch(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        channel = robot._channel = Mock()
        channel.recv.return_value = ("error", "GetTaskInfo is not ready.")
        self.assertFalse(robot.play_recording("test1")["accepted"])
        channel.close.assert_not_called()
        self.assertEqual(channel.send.call_count, 1)
        self.assertIsNone(robot._play_key)

    def test_stop_only_addresses_this_cards_dispatched_key(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        self.assertIs(robot.stop_playback("other")["accepted"], False)
        robot._connect.assert_not_called()
        robot._channel = Mock()
        robot._channel.recv.side_effect = [("ready", "test1"), ("result", {"accepted": True})] * 2
        self.assertTrue(robot.play_recording("test1")["accepted"])
        self.assertFalse(robot.stop_playback("other")["accepted"])
        self.assertTrue(robot.stop_playback("test1")["accepted"])
        self.assertEqual(robot._channel.send.call_args_list[2].args[0][:2], ("stop", "test1"))
        self.assertFalse(robot.stop_playback("test1")["accepted"])

    def test_filename_substitution_is_rejected_before_dispatch(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        channel = robot._channel = Mock()
        channel.recv.return_value = ("ready", "test1_1234_12.csv")
        self.assertFalse(robot.play_recording("test1")["accepted"])
        self.assertEqual(channel.send.call_count, 1)
        self.assertIsNone(robot._play_key)

    def test_lost_reply_after_dispatch_is_unknown_and_not_retried(self):
        robot = RecordingRobot(0)
        channel = Mock()
        robot._channel = channel
        robot._connect = Mock()
        channel.recv.side_effect = [("ready", "id"), EOFError("DDS worker exited")]
        reply = robot.play_recording("id")
        self.assertIsNone(reply["accepted"])
        self.assertEqual(robot._play_key, "id")
        self.assertEqual(channel.send.call_count, 2)
        self.assertEqual(channel.send.call_args.args, ("dispatch",))
        self.assertIs(robot.stop_playback("different")["accepted"], False)

    def test_finish_forwards_snapshot_and_never_retries_on_lost_stop_reply(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        channel = robot._channel = Mock()
        channel.recv.side_effect = [("ready", None), EOFError("DDS worker exited")]
        baseline = frozenset({("Wave", "Wave_1234_12.csv", 1234, 12)})
        reply = robot.finish_recording(baseline)
        self.assertIsNone(reply["accepted"])
        self.assertEqual(channel.send.call_args_list[0].args[0][:2], ("save", baseline))
        self.assertEqual(channel.send.call_count, 2)
        self.assertEqual(channel.send.call_args.args, ("dispatch",))

    def test_worker_cannot_dispatch_a_different_edit_target(self):
        for action in ("delete", "rename"):
            with self.subTest(action=action):
                robot = RecordingRobot(0)
                robot._connect = Mock()
                channel = robot._channel = Mock()
                channel.recv.return_value = ("ready", "Other")
                result = (robot.delete_recording("Wave") if action == "delete"
                          else robot.rename_recording("Wave", "Hello"))
                self.assertIs(result["accepted"], False)
                self.assertEqual(channel.send.call_count, 1)
                self.assertEqual(channel.send.call_args.args[0][1]["resource_key"], "Wave")


class RecordingLibraryTests(unittest.TestCase):
    def setUp(self):
        self.vendor = object.__new__(_Vendor)
        self.vendor.ready = Mock()
        self.vendor.catalog = Mock()
        self.vendor._request = Mock(side_effect=lambda *_: Mock())
        self.vendor._write = Mock(return_value=NS(header=header()))
        self.old, self.new = _catalog([resource("Wave", "/motions/Wave_1234_12.csv"),
                                       resource("unnamed", "/motions/unnamed_1234_12.csv")])

    def execute(self, action, target, *catalogs):
        self.vendor.catalog.side_effect = catalogs
        return self.vendor.execute(action, target, time.monotonic() + 2, Mock())

    def test_named_recording_renames_only_the_new_unnamed_row(self):
        start = self.execute("record", "问好", [self.old])
        self.assertEqual(start["_baseline"], {("Wave", "Wave_1234_12.csv", 1234, 12)})
        saved = self.execute("save", start["_baseline"], [self.old, self.new])
        self.assertTrue(saved["save_confirmed"])
        self.assertEqual(saved["_catalog"], [self.old, self.new])
        renamed = dict(self.new, resource_key="问好", name="问好_1234_12.csv")
        result = self.execute("rename_saved", {"new_name": "问好", "baseline": start["_baseline"]},
                              [self.old, self.new], [renamed, self.old])
        service, req = self.vendor._write.call_args.args[:2]
        self.assertEqual(service, "RenameResource")
        self.assertEqual((req.resource_type, req.old_resource_name, req.new_resource_name,
                          req.duration), (3, "unnamed", "问好", 12))
        self.assertTrue(result["catalog_confirmed"])
        self.assertEqual(result["_catalog"], [renamed, self.old])

    def test_unnamed_save_waits_only_for_catalog_and_sends_stop_once(self):
        start = self.execute("record", "", [])
        self.assertEqual(start["_baseline"], frozenset())
        self.vendor._write.reset_mock()
        self.vendor.catalog.reset_mock()
        with patch("recording_robot.time.sleep") as wait:
            saved = self.execute("save", start["_baseline"], [], [self.new])
        self.assertTrue(saved["save_confirmed"])
        self.assertNotIn("_baseline", saved)
        wait.assert_called_once()
        self.vendor._write.assert_called_once()
        service, req = self.vendor._write.call_args.args[:2]
        self.assertEqual((service, req.operation_type), ("RecordMotion", req.RECORD_OP_STOP))
        self.assertEqual(self.vendor.catalog.call_count, 2)
        self.assertTrue(all(c.kwargs["strict"] for c in self.vendor.catalog.call_args_list))

    def test_save_acceptance_alone_or_ambiguous_catalog_never_confirms(self):
        baseline = self.execute("record", "", [self.old])["_baseline"]
        self.vendor._write.return_value = NS(header=header(state=200))
        for change in (TimeoutError("catalog"), [self.new], [dict(self.old, duration=9), self.new],
                       [self.old, dict(self.new, resource_key="other")]):
            with self.subTest(change=change):
                self.vendor._write.reset_mock()
                saved = self.execute("save", baseline, change)
                self.assertIs(saved["accepted"], True)
                self.assertIs(saved["save_confirmed"], False)
                self.assertNotIn("_catalog", saved)
                self.assertIn("unconfirmed", saved["message"])
                self.vendor._write.assert_called_once()

    def test_save_verification_respects_call_deadline_and_two_second_limit(self):
        with patch("recording_robot.time.monotonic", return_value=10):
            for deadline, expected in ((10.5, 10.5), (20, 12)):
                with self.subTest(deadline=deadline):
                    self.vendor.catalog.return_value = [self.new]
                    saved = self.vendor.execute("save", frozenset(), deadline, Mock())
                    self.assertTrue(saved["save_confirmed"])
                    self.assertEqual(self.vendor.catalog.call_args.args[0], expected)

    def test_save_rejection_does_not_poll_or_repeat(self):
        self.vendor._write.return_value = NS(header=header(state=2))
        saved = self.execute("save", frozenset())
        self.assertIs(saved["accepted"], False)
        self.assertIs(saved["save_confirmed"], False)
        self.vendor.catalog.assert_not_called()
        self.vendor._write.assert_called_once()

    def test_name_collisions_and_ambiguous_catalog_changes_never_write(self):
        for name, rows in (("wave", [self.old]), ("问好", [self.new]), ("", [self.new])):
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.execute("record", name, rows)
        with self.assertRaises(ValueError):
            self.execute("rename_saved", {"new_name": "问好", "baseline": frozenset()},
                         [self.old, self.new])
        self.vendor._write.assert_not_called()

    def test_key_only_edits_reject_collisions_with_other_motion_types(self):
        existing = resource("Wave", "/other/Wave.csv", kind=1)
        with self.assertRaises(ValueError):
            _catalog([existing, resource("Wave", "/teach/Wave.csv")], strict=True)
        with self.assertRaises(ValueError):
            _catalog([existing], strict=True, reserved=("wave",))

    def test_manual_edits_reject_unknown_ambiguous_or_replaced_names(self):
        replacement = dict(self.old, name="Wave_9999_12.csv", timestamp=9999)
        for action in ("rename", "delete"):
            for key, rows, expected in (("wave", [self.old], None), ("missing", [], None),
                                        ("Wave", [self.old, replacement], None),
                                        ("Wave", [replacement], self.old)):
                with self.subTest(action=action, key=key, rows=rows), self.assertRaises(ValueError):
                    self.execute(action, {"resource_key": key, "new_name": "Hi", "expected": expected}, rows)
        self.vendor._write.assert_not_called()

    def test_manual_rename_uses_the_exact_key_without_prior_list(self):
        renamed = dict(self.old, resource_key="问好", name="问好_1234_12.csv")
        result = self.execute("rename", {"resource_key": "Wave", "new_name": "问好"},
                              [self.new, self.old], [self.new, renamed])
        self.assertTrue(result["catalog_confirmed"])
        self.vendor._write.assert_called_once()
        service, req, key = self.vendor._write.call_args.args[:3]
        self.assertEqual((service, req.old_resource_name, req.new_resource_name, key),
                         ("RenameResource", "Wave", "问好", "Wave"))

    def test_delete_sends_one_key_and_checks_failures_and_fresh_catalog(self):
        rows = [self.old, self.new]
        for failed, deleted, after, accepted in ((["Wave"], [], [self.new], False),
                                                  ([], ["Wave"], rows, None),
                                                  ([], ["other"], [self.new], None),
                                                  ([], ["Wave"], [self.new], True)):
            with self.subTest(accepted=accepted):
                self.vendor._write.reset_mock()
                self.vendor._write.return_value = NS(header=header(), failed_files=failed, deleted_files=deleted)
                result = self.execute("delete", {"resource_key": "Wave"}, rows, after)
                self.vendor._write.assert_called_once()
                service, req = self.vendor._write.call_args.args[:2]
                self.assertEqual((service, req.custome_motion_files), ("DeleteResource", ["Wave"]))
                self.assertIs(result["accepted"], accepted)
                self.assertEqual(result.get("catalog_confirmed", False), accepted is True)
                self.assertEqual(result.get("_catalog"), after if accepted is True else None)

    def test_abort_capture_sends_record_op_abort_without_catalog_or_save_checks(self):
        vendor = object.__new__(_Vendor)
        req = NS(token=NS(), RECORD_AREA_UPPER=1, RECORD_OP_START=1, RECORD_OP_STOP=2, RECORD_OP_ABORT=3)
        vendor._request = Mock(return_value=req)
        vendor._write = Mock(return_value=NS(header=header(code=0, state=1)))
        vendor.catalog = Mock()
        vendor.ready = Mock()
        vendor._saved_recording = Mock()
        result = vendor.execute("abort_capture", None, time.monotonic() + 2, Mock())
        self.assertIs(result["accepted"], True)
        self.assertEqual((result["code"], result["status"]), (0, 1))
        service, sent_req, target = vendor._write.call_args.args[:3]
        self.assertEqual(service, "RecordMotion")
        self.assertEqual((sent_req.record_area, sent_req.operation_type, target), (1, 3, None))
        self.assertEqual(sent_req.token.source, "motus_q1_action_recording")
        vendor.catalog.assert_not_called()
        vendor.ready.assert_not_called()
        vendor._saved_recording.assert_not_called()

    def test_robot_abort_capture_waits_for_lock_and_returns_result(self):
        robot = RecordingRobot(0)
        robot._connect = Mock()
        robot._lock = Mock()
        channel = robot._channel = Mock()
        channel.recv.side_effect = [("ready", None), ("result", {"accepted": True, "code": 0, "status": 1})]
        robot._lock.acquire.return_value = True
        reply = robot.abort_capture()
        self.assertEqual((reply["accepted"], reply["code"], reply["status"]), (True, 0, 1))
        robot._lock.acquire.assert_called_once_with(timeout=0.7)
        self.assertEqual(channel.send.call_args_list[0].args[0][:2], ("abort_capture", None))
        robot._lock.release.assert_called_once_with()

    def test_guard_rejects_custom_upper_with_teaching_specific_message(self):
        info_msg = NS(current_action=NS(value=1014), action_desc="BIPED_CUSTOM_UPPER",
                      status=NS(value=100), switch_ready=True, source="")
        state_msg = NS(action_info=info_msg, is_moving=False, is_fallen=False,
                       lift_state=NS(is_lifted=False), task_info=NS(task_id=0),
                       motion_status=NS(player_state=NS(value=0), motion="", current_steps=0))
        torso = NS(pose=NS(pose=NS(orientation=NS(w=1, x=0, y=0, z=0))))
        common = (2.0, common_state(state_msg))
        info = reconcile_action(action_info(info_msg), common, 2.2)
        with self.assertRaises(ValueError) as ctx:
            _guard(info, common, select_posture({TORSO_ORIENTATION: (2.0, torso)}, 2.2))
        self.assertNotIn("switch_replay_mode", str(ctx.exception))
        self.assertIn("BIPED_WALK_RUN", str(ctx.exception))
        self.assertNotIn("站立互动／舞蹈", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
