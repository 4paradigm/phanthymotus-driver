"""RM75 weighing tests without ROS or hardware."""
import ctypes
import threading
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import test_realman_pick_place  # Set up driver imports like the transfer suite.
from hardware import _sdk_result
from realman.rm75_6f_v import weigh
from realman.rm75_6f_v.wrist_scale import G, WristScale, _window


def window(z, time=0, angle=0):
    return _window([((0, 0, z), (angle,) * 7)] * 15, time)


class ScaleTests(unittest.TestCase):
    def test_force_array(self):
        force = (ctypes.c_float * 6)(*range(6))
        data = _sdk_result("rm_get_force_data", (0, {"force_data": force}))
        self.assertEqual(data["force_data"], list(range(6)))

    def setUp(self):
        self.scale = WristScale(None, {})
        self.scale.tare(window(2))

    def test_interpolation(self):
        result = self.scale.measure(window(2.05 + G / 10, 1), window(2.2, 4))
        self.assertEqual(result["mass_g"], 100)
        self.assertEqual(result["baseline_source"], "interpolated")

    def test_pose(self):
        load = window(3, 1, 1.1)
        self.assertEqual(self.scale.measure(load, window(2, 2))["code"], "baseline_pose_mismatch")
        self.assertEqual(self.scale.measure(load, window(2, 2, 1))["baseline_source"], "release")

    def test_resolution(self):
        self.assertEqual(self.scale.measure(window(2), window(2))["code"], "below_resolution")

    def test_compensation(self):
        def sample(z, external):
            return replace(window(z), z_span_n=.1, compensated_z_n=external, compensated_z_span_n=.01)
        self.scale.tare(sample(2, 0))
        for delta, source in [(.95, "zero_force_data"), (-1, "force_data"), (2, "force_data")]:
            result = self.scale.measure(sample(3, delta), sample(2, 0))
            self.assertEqual(result["force_source"], source)

    def test_single_resample(self):
        cycle = Mock(result={}, scale=self.scale)
        cycle.transfer.check.return_value = {"pose": [0] * 6}
        noisy = replace(window(2), force_span_n=.31)
        self.assertFalse(noisy.noisy(empty=False))
        self.scale.sample = Mock(side_effect=[noisy, window(2)])
        weigh._Cycle._sample(cycle, "tare")
        self.assertEqual(self.scale.sample.call_count, 2)
        self.assertEqual(cycle.result["resampled"]["tare"]["code"], "unstable_tare")


class CardTests(unittest.TestCase):
    def setUp(self):
        self.card = weigh.WeighPlugin(Mock(), {}, None, {}, pick_place=Mock(), inputs=Mock())

    def start_cycle(self):
        with patch.object(weigh, "Completion") as completion:
            cycle = weigh._Cycle(self.card, "pear", {"speed_percent": 10}, {}, {})
            completion.assert_called_once_with(self.card.get_tool()["name"])
        cycle.completion.send.return_value = ("accepted", None)
        self.card.arm.motion_lock = threading.Lock()
        self.card.arm.motion_lock.acquire()
        self.card._active = cycle
        return cycle

    def cancel_during_motion(self):
        cycle = self.start_cycle()
        self.card.safety["max_motion_seconds"] = 300
        cycle.scale.check_sensor = Mock()

        def interrupt():
            cycle.sent = True
            self.card.dispatch("cancel", {})
            cycle.motion.check_cancel()

        cycle._observe = interrupt
        self.card._worker(cycle)
        self.card.arm.command.assert_called_once_with("rm_set_arm_slow_stop")
        self.assertEqual(self.card._last_job["status"], "cancelled")
        return cycle.result

    def test_cancel_during_motion(self):
        with patch.object(weigh._Motion, "settled") as settled:
            result = self.cancel_during_motion()
            settled.assert_called_once()
        self.assertFalse(result["recovery_required"])
        self.assertFalse(self.card.arm.motion_lock.locked())

    def test_failed_stop_blocks_reset(self):
        self.card.arm.command.side_effect = RuntimeError("stop failed")
        result = self.cancel_during_motion()
        self.assertEqual(result["stop_error"], "stop failed")
        self.assertTrue(result["recovery_required"])
        reply = self.card.dispatch("reset", {"confirm": True, "palm_empty": True})
        self.assertEqual(reply["code"], "recovery_required")
        self.assertTrue(self.card.arm.motion_lock.locked())

    def test_unconfirmed_final_close(self):
        cycle = self.start_cycle()
        cycle.result.update(returned=True, measurement={"valid": True, "mass_g": 70})
        t = cycle.transfer = Mock()
        t.gripper.wait_for_position.return_value = False
        t.progress.side_effect = lambda: {"holding_object_possible": t.holding_object_possible}
        cycle.run = cycle._close_empty
        self.card._worker(cycle)
        reply = self.card.dispatch("read", {"action_id": cycle.action_id})
        self.assertEqual(reply["code"], "close_unconfirmed")
        self.assertTrue(reply["recovery_required"])
        self.assertTrue(self.card.arm.motion_lock.locked())
        self.assertNotIn("mass_g", reply)

    def test_invalid_target_position(self):
        for position in ([1.01, 0], [0, -1.01], [0, float("nan")], [0], None):
            with self.subTest(position=position), self.assertRaises(weigh.MeasurementError) as error:
                weigh._select([dict(name="pear", position=position, confidence=.9)], "pear")
            self.assertEqual(error.exception.code, "invalid_target_position")
        obj = dict(name="pear", position=[-1, 1], confidence=.9)
        self.assertEqual(weigh._select([obj], "pear"), ([-1, 1], .9))

    def test_interrupt(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-resource"], ["arm"])
        self.assertEqual(set(schema["properties"]["action"]["enum"]), {"prepare", "weigh", "reset", "read"})
        self.assertEqual(self.card.dispatch("weigh", {})["code"], "confirmation_required")
        active = self.card._active = Mock(action_id="current")
        self.card.dispatch("cancel", {"action_id": "old"})
        active.request_stop.assert_not_called()
        self.card.dispatch(schema["x-hooks"]["on_interrupt_motion"]["action"], {})
        active.request_stop.assert_called_once()

    def test_recovery(self):
        lock = self.card.arm.motion_lock = threading.Lock()
        lock.acquire()
        cycle = Mock(result={"recovery_required": True})
        self.card._finish(cycle, "cancelled")
        self.card.dispatch("reset", {"confirm": True})
        self.assertTrue(lock.locked())
        args = {"confirm": True, "palm_empty": True}
        with patch.object(weigh, "_Motion") as motion:
            motion.return_value.settled.side_effect = RuntimeError("not idle")
            self.card.dispatch("reset", args)
            self.assertTrue(lock.locked())
            motion.return_value.settled.side_effect = None
            reply = self.card.dispatch("reset", args)
            self.assertEqual(reply["state"], "reset")
            self.assertFalse(self.card._recovery)
            self.assertFalse(lock.locked())

    def test_invalid_speed_returns_error(self):
        self.card.safety["max_speed_percent"] = 101
        for action in ("read", "info"):
            self.assertEqual(self.card.dispatch(action, {})["code"], "preflight_failed")

    def test_weigh_rejects_undeclared_side(self):
        reply = self.card.dispatch("weigh", {"target": "pear", "confirm_motion": True, "side": "right"})
        self.assertEqual(reply["code"], "bad_arguments")
        self.assertNotIn("side", reply)
        self.card.arm.command.assert_not_called()

    @patch.object(weigh, "Completion", Mock())
    def test_cycle(self):
        self.card.safety["max_motion_seconds"] = 300
        for pos, load, error in [(500, .7, None), (0, .7, "grip_unconfirmed"),
                                 (500, 0, "below_resolution")]:
            with self.subTest(pos=pos, load=load):
                cycle = weigh._Cycle(self.card, "pear", {"speed_percent": 10, "pick_grip_force": 15}, {}, {})
                t = cycle.transfer = Mock(targets=[[0, 0]])
                t.base.return_value = [0, 0, .1]
                t.progress.return_value = {}
                t.gripper.state.return_value = {"pos": [pos], "speed": [0]}
                t.gripper.force.return_value = None
                events = []
                cycle._observe = lambda: events.append("observe")
                cycle.scale.check_sensor = Mock()
                cycle.cancel.wait = Mock(return_value=False)
                samples = iter([window(2), window(2 + load, 1), window(2, 2)])
                cycle.scale.sample = lambda *a, **kw: next(samples)
                t.check.return_value = {"pose": [0] * 6}

                def transfer(stage, top, **kwargs):
                    events.append(stage)
                    if stage == "pick":
                        self.assertNotIn("close_wait_s", kwargs)
                        kwargs["on_pick_ready"](None)
                    else:
                        self.assertTrue(kwargs["leave_open"])
                    return top

                t.cycle.side_effect = transfer
                t.set_stage.side_effect = events.append
                status = cycle.run()
                self.assertTrue(cycle.result["returned"])
                self.assertEqual(events[:5], ["observe", "move_to_pick", "pick", "place", "return"])
                if error:
                    self.assertEqual(status, "error")
                    self.assertEqual(cycle.result["code"], error)
                    self.assertNotIn("mass_g", cycle.result)
                    t.gripper.move.assert_not_called()
                else:
                    self.assertEqual(status, "completed")
                    self.assertEqual(events[5:], ["close_empty", "finished"])
                    t.gripper.move.assert_called_once_with(0)
                    self.assertEqual(cycle.result["mass_g"], 71.4)

    def test_read(self):
        result = dict(object="orange", mass_g=70, ok=True, valid=True, returned=True, gripper_closed=True)
        self.card._last_job = dict(action_id="current", status="completed", result=result)
        self.assertEqual(self.card.dispatch("read", {"action_id": "old"})["code"], "unknown_action")
        args = {"action_id": "current"}
        result.update(calibrated=False, scale_source="default", warnings=["uncalibrated"])
        reply = self.card.dispatch("read", args)
        self.assertEqual(reply["mass_g"], 70)
        self.assertEqual(reply["warnings"], ["uncalibrated"])
        self.assertIn("orange称重结果为 约 70 克", reply["summary"])
        for key in ("ok", "valid", "returned", "gripper_closed"):
            with patch.dict(result, {key: False}):
                self.assertNotIn("mass_g", self.card.dispatch("read", args))
        self.card._last_job["status"] = "cancelled"
        self.assertNotIn("mass_g", self.card.dispatch("read", args))
