"""RM75 weighing tests without ROS or hardware."""
import ctypes
import threading
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

import test_realman_pick_place  # Set up driver imports like the transfer suite.
from hardware import _sdk_result
import rm75_weigh as weigh
from wrist_scale import G, WristScale, _window


def window(z, time=0, angle=0):
    return _window([((0, 0, z), (angle,) * 7)] * 15, time, wall_timestamp=0)


class ScaleTests(unittest.TestCase):
    def test_force_array(self):
        force = (ctypes.c_float * 6)(*range(6))
        zero = (ctypes.c_float * 6)()
        data = _sdk_result("rm_get_force_data", (0, {"force_data": force, "zero_force_data": zero}))
        self.assertEqual(data["zero_force_data"], [0.0] * 6)
        self.assertEqual(data["force_data"], list(range(6)))

    def test_sdk_arrays_outside_force_data(self):
        values = (ctypes.c_float * 2)(1.5, -2.5)
        expected = [1.5, -2.5]
        self.assertEqual(_sdk_result("other_method", (0, values)), expected)
        self.assertEqual(_sdk_result("other_method", (0, {"samples": [values]}, 7)),
                         [{"samples": [expected]}, 7])

    def setUp(self):
        self.scale = WristScale(None, {})
        self.scale.tare(window(2))

    def test_interpolation(self):
        result = self.scale.measure(window(2.05 + G / 10, 1), window(2.2, 4))
        self.assertEqual(result["mass_g"], 100)
        self.assertEqual(result["baseline_source"], "interpolated")

    def test_scale_direction_and_identity(self):
        for factor, grams, calibrated in ((1.0, 105, False), (1.05, 100, True)):
            scale = WristScale(None, {"scale": factor})
            scale.tare(window(2))
            result = scale.measure(window(2 + .105 * G, 1))
            self.assertEqual(result["mass_g"], grams)
            self.assertEqual(result["calibrated"], calibrated)
            self.assertEqual(result["scale_source"], "manual" if calibrated else "default")
            self.assertEqual(result["warnings"], [] if calibrated else ["uncalibrated"])

    def test_pose(self):
        load = window(3, 1, 1.1)
        self.assertEqual(self.scale.measure(load, window(2, 2))["code"], "baseline_pose_mismatch")
        self.assertEqual(self.scale.measure(load, window(2, 2, 1))["baseline_source"], "release")

    def test_zero_joint_does_not_skip_baseline_check(self):
        load = replace(window(3, 1), joints_deg=(0.0, 1.1, 0.0, 0.0, 0.0, 0.0, 0.0))
        release = window(2, 2)
        mismatch = self.scale.measure(load, release)
        self.assertEqual(mismatch["code"], "baseline_pose_mismatch")
        self.assertEqual(mismatch["baseline_joint_error_deg"], {"tare": 1.1, "release": 1.1})
        self.assertNotIn("mass_g", mismatch)

        matching = replace(release, joints_deg=load.joints_deg)
        self.assertEqual(self.scale.measure(load, matching)["baseline_source"], "release")
        self.scale.tare(replace(window(2), joints_deg=load.joints_deg))
        self.assertEqual(self.scale.measure(load, release)["baseline_source"], "tare")
        result = self.scale.measure(load, matching)
        self.assertTrue(result["valid"])
        self.assertEqual(result["baseline_source"], "interpolated")

    def test_resolution(self):
        self.assertEqual(self.scale.measure(window(2), window(2))["code"], "below_resolution")

    def test_sample_clocks(self):
        scale = WristScale(None, {}, clock=lambda: 12.5, wall_clock=lambda: 1704067200)
        scale.check_sensor = scale._sample_once = Mock(return_value=((0, 0, 2), (0,) * 7, None))
        reading = scale.sample(threading.Event(), interval_s=0)
        self.assertEqual(reading.timestamp, 12.5)
        self.assertEqual(scale.stats(reading)["measured_at"], "2024-01-01T00:00:00+00:00")

    def test_zero_compensated_force_is_valid(self):
        client = Mock()
        client.call.side_effect = {
            "rm_get_robot_info": {"arm_dof": 7, "force_type": "6F"},
            "rm_get_joint_degree": [0.0] * 7,
            "rm_get_force_data": {"force_data": [0, 0, 2, 0, 0, 0], "zero_force_data": [0.0] * 6},
        }.__getitem__
        reading = WristScale(client, {}).sample(threading.Event(), interval_s=0)
        self.assertEqual(reading.compensated_z_n, 0.0)
        self.assertEqual(reading.compensated_z_span_n, 0.0)

    def test_compensation(self):
        def sample(z, external):
            return replace(window(z), z_span_n=.1, compensated_z_n=external, compensated_z_span_n=.01)
        self.scale.tare(sample(2, 0))
        for delta, source in [(.95, "zero_force_data"), (-1, "force_data"), (2, "force_data")]:
            result = self.scale.measure(sample(3, delta), sample(2, 0))
            self.assertEqual(result["force_source"], source)

    def test_single_resample(self):
        cycle = Mock(result={}, scale=self.scale)
        noisy = replace(window(2), force_span_n=.31)
        self.assertFalse(noisy.noisy(empty=False))
        self.scale.sample = Mock(side_effect=[noisy, window(2)])
        cycle.transfer.check.side_effect = lambda: {"pose": [self.scale.sample.call_count] * 6}
        weigh._Cycle._sample(cycle, "tare")
        self.assertEqual(self.scale.sample.call_count, 2)
        self.assertEqual(cycle.result["resampled"]["tare"]["code"], "unstable_tare")
        self.assertEqual(cycle.result["resampled"]["tare"]["pose"], [1] * 6)
        self.assertEqual(cycle.result["tare"]["pose"], [2] * 6)


class CardTests(unittest.TestCase):
    def setUp(self):
        self.card = weigh.WeighPlugin(Mock(), {}, None, {}, motion_config=Mock(return_value={}), inputs=Mock())

    def start_cycle(self):
        with patch.object(weigh, "Completion") as completion:
            cycle = weigh._Cycle(self.card, "pear", {"speed_percent": 10}, {}, {})
            completion.assert_called_once_with(self.card.get_tool()["name"])
        cycle.completion.send.return_value = ("accepted", None)
        self.card.arm.motion_lock = threading.Lock()
        self.card.arm.motion_lock.acquire()
        self.card._active = cycle
        return cycle

    def stop_during_motion(self, hook_name="on_interrupt_motion"):
        cycle = self.start_cycle()
        self.card.safety["max_motion_seconds"] = 300
        cycle.scale.check_sensor = Mock()

        moving = threading.Event()

        def wait_for_stop():
            cycle.sent = True
            moving.set()
            cycle.cancel.wait(3)
            cycle.motion.check_cancel()

        cycle._observe = wait_for_stop
        worker = threading.Thread(target=self.card._worker, args=(cycle,))
        worker.start()
        self.assertTrue(moving.wait(3))
        hook = self.card.get_tool()["inputSchema"]["x-hooks"][hook_name] if hook_name else {"action": "stop"}
        reply = self.card.dispatch(**hook, args={})
        worker.join(3)
        self.assertFalse(worker.is_alive())
        if hook_name:
            self.assertEqual(reply["state"], "ready")
            self.card.inputs.stop.assert_not_called()
        else:
            self.assertEqual(reply["state"], "idle")
            self.card.inputs.stop.assert_called_once()
        self.card.arm.command.assert_called_once_with("rm_set_arm_slow_stop")
        self.assertEqual(self.card._last_job["status"], "cancelled")
        return cycle.result

    def test_stop_during_motion(self):
        with patch.object(weigh._Motion, "settled") as settled:
            result = self.stop_during_motion()
            settled.assert_called_once()
        self.assertFalse(result["recovery_required"])
        self.assertFalse(self.card.arm.motion_lock.locked())
        self.configure_station()
        self.card._prepare = Mock(return_value={"state": "ready"})
        self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["state"], "ready")

    def test_idle_interrupt_preserves_inputs(self):
        for hook in self.card.get_tool()["inputSchema"]["x-hooks"].values():
            self.assertEqual(self.card.dispatch(**hook, args={})["state"], "ready")
        self.card.inputs.stop.assert_not_called()
        self.card.arm.command.assert_not_called()

    def test_stop_card_during_motion(self):
        with patch.object(weigh._Motion, "settled"):
            self.stop_during_motion(hook_name=None)
        self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["code"], "stopped")
        self.assertEqual(self.card.dispatch("stopmotion", {})["state"], "idle")

    def test_failed_stop_blocks_reset(self):
        self.card.arm.command.side_effect = RuntimeError("stop failed")
        result = self.stop_during_motion("on_interrupt_all")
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
        self.assertEqual(self.card.dispatch("reset", {"confirm": True})["code"], "recovery_required")
        self.assertTrue(self.card.arm.motion_lock.locked())
        with patch.object(weigh._Motion, "settled") as settled:
            reset = self.card.dispatch("reset", {"confirm": True, "palm_empty": True})
        settled.assert_called_once()
        self.assertEqual(reset["state"], "reset")
        self.assertFalse(self.card.arm.motion_lock.locked())
        self.assertFalse(self.card._motion_blocked)

    def test_cancel_after_measurement_clears_mass(self):
        cycle = self.start_cycle()
        cycle.motion = weigh._Motion(self.card.arm, cycle.cancel, 300)
        masses = dict(mass_g=70, mass_kg=.07, raw_kg=.07, raw_sensor_mass_g=71)

        def finish_measurement():
            cycle.result.update(masses, ok=True, valid=True, returned=True, gripper_closed=True)
            cycle.cancel.set()
            return "completed"

        cycle.run = finish_measurement
        self.card._worker(cycle)
        reply = self.card.dispatch("read", {"action_id": cycle.action_id})
        self.assertEqual(reply["status"], "cancelled")
        self.assertFalse(reply["valid"])
        self.assertTrue(masses.keys().isdisjoint(self.card._last_job["result"]))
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
        self.assertEqual(schema["x-resource"], "arm")
        actions = {"prepare", "weigh", "reset", "read"}
        self.assertEqual(set(schema["properties"]["action"]["enum"]), actions)
        self.assertEqual(set(schema["x-action-params"]), actions)
        self.assertEqual(schema["x-hooks"], {"on_interrupt_motion": {"action": "stopmotion"},
                                             "on_interrupt_all": {"action": "stopmotion"}})
        self.assertEqual(schema["x-completion"]["actions"], ["weigh"])
        self.assertEqual(self.card.dispatch("weigh", {})["code"], "confirmation_required")
        self.assertEqual(self.card.dispatch("cancel", {})["code"], "unsupported_action")

    def test_motion_config(self):
        source = {"speed_percent": 50, "x_compensation_mm": 17}
        self.card.motion_config.return_value = source
        props = self.card.get_tool()["configSchema"]["properties"]
        self.assertEqual(props["speed_percent"]["maximum"], 10)
        self.assertEqual(props["speed_percent"]["default"], 10)
        self.assertEqual(props["x_compensation_mm"]["default"], 17)
        self.assertNotIn("place_descent_mm", props)
        self.assertTrue(self.card.dispatch("config", {"speed_percent": 7, "pick_grip_force": 23})["ok"])
        for invalid in ({"speed_percent": 11}, {"pick_grip_force": 3.9}, {"place_descent_mm": 20},
                        {"observation_joints_deg": "0,0"}, {"x_compensation_mm": 8, "pick_descent_mm": 0}):
            self.assertEqual(self.card.dispatch("config", invalid)["code"], "INVALID_CONFIG")
        self.assertEqual(source["speed_percent"], 50)
        source["x_compensation_mm"] = 18
        config = self.card.dispatch("read", {})["motion_config"]
        self.assertEqual(config["speed_percent"], 7)
        self.assertEqual(config["x_compensation_mm"], 18)
        self.assertEqual(config["pick_grip_force"], 23)

    def test_calibration_status_matches_scale_validation(self):
        self.card.motion_config.return_value = {"speed_percent": 10}
        self.assertFalse(self.card.dispatch("read", {})["calibrated"])
        for value in (0, -1, True, "1", float("nan"), float("inf")):
            with self.subTest(value=value):
                self.card.settings["scale"] = value
                self.assertFalse(self.card.dispatch("read", {})["calibrated"])
                self.assertFalse(self.card.dispatch("info", {})["calibrated"])
                with self.assertRaises(ValueError):
                    WristScale(None, self.card.settings)
        self.card.settings["scale"] = 1.0
        self.assertFalse(self.card.dispatch("read", {})["calibrated"])
        self.card.settings["scale"] = 1.05
        self.assertTrue(self.card.dispatch("read", {})["calibrated"])
        self.assertEqual(WristScale(None, self.card.settings).scale, 1.05)

    def test_speed_limits(self):
        self.card.motion_config.return_value = {"speed_percent": 50}
        self.assertEqual(self.card.dispatch("read", {})["speed_percent"], 10)
        self.card.safety["max_speed_percent"] = 5
        self.assertEqual(self.card.dispatch("read", {})["speed_percent"], 5)
        self.card.safety["max_speed_percent"] = 50
        self.assertEqual(self.card.dispatch("read", {})["speed_percent"], 10)
        self.card.motion_config.return_value = {"speed_percent": 8}
        self.assertEqual(self.card.dispatch("read", {})["speed_percent"], 8)

    def configure_station(self):
        self.card.vision["enabled"] = True
        self.card.arm.status.return_value = {"endpoint": "arm:8080"}
        self.card.inputs.identity.return_value = {"serial_number": "camera"}
        self.card.inputs.info.return_value = {"fresh": True}
        self.card.motion_config.side_effect = lambda: {"speed_percent": 50}

    def test_device_bindings(self):
        self.configure_station()
        self.card._prepare = Mock(return_value={"state": "ready"})
        for value in ("", None, "  "):
            self.card.vision.update(endpoint=value, camera_serial=value)
            self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["state"], "ready")
        for key, code in [("endpoint", "wrong_controller"), ("camera_serial", "wrong_camera")]:
            with patch.dict(self.card.vision, {key: "another"}):
                self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["code"], code)
        self.card.arm.command.assert_not_called()

    @patch.object(weigh, "Completion", Mock())
    @patch.object(weigh.threading, "Thread", Mock())
    def test_motion_deadline_and_speed_at_start(self):
        self.configure_station()
        self.assertTrue(self.card.dispatch("config", {"pick_grip_force": 25})["ok"])
        for safety, expected in [({}, 300), ({"max_motion_seconds": 120}, 120)]:
            with self.subTest(safety=safety), patch.dict(self.card.safety, safety):
                reply = self.card.dispatch("weigh", {"confirm_motion": True, "target": "pear"})
                self.assertEqual(reply["state"], "running")
                self.assertEqual(self.card._active.config["speed_percent"], 10)
                self.assertEqual(self.card._active.config["pick_grip_force"], 25)
                self.assertEqual(self.card.dispatch("config", {"speed_percent": 7})["code"], "ACTION_IN_PROGRESS")
                self.assertEqual(self.card._active.motion_seconds, expected)
                schema = self.card.get_tool()["inputSchema"]
                self.assertEqual(schema["x-completion"]["timeout"], expected + 30)
                self.card._active = None
        self.card.arm.command.assert_not_called()

    def test_invalid_motion_deadline(self):
        self.configure_station()
        for value in (0, -1, True, "300", None, float("nan"), float("inf")):
            with self.subTest(value=value):
                self.card.safety["max_motion_seconds"] = value
                self.card.get_tool()
                for action, args in [("prepare", {"confirm": True}), ("weigh", {"target": "pear", "confirm_motion": True})]:
                    reply = self.card.dispatch(action, args)
                    self.assertEqual(reply["code"], "preflight_failed")
                    self.assertIn("max_motion_seconds", reply["error"])
        self.card.arm.motion_lock.acquire.assert_not_called()

    def test_prepare_checks_force_with_live_inputs_and_vision_disabled(self):
        self.configure_station()
        self.card.vision["enabled"] = False
        with patch.object(WristScale, "sample", side_effect=[window(2), window(2.1)]):
            reply = self.card.dispatch("prepare", {"confirm": True})
        self.assertEqual(reply["code"], "inputs_unavailable")
        self.assertFalse(reply["moved"])
        self.assertEqual(reply["force_check"]["first"]["force_n"][2], 2)
        self.assertEqual(reply["force_check"]["second"]["force_n"][2], 2.1)
        self.card.arm.motion_lock.release.assert_called_once()
        result = self.card.dispatch("weigh", {"target": "pear", "confirm_motion": True})
        self.assertEqual(result["code"], "vision_disabled")
        self.card.arm.command.assert_not_called()

    def test_grip_confirmation_excludes_both_endpoints(self):
        held = {"pos": [500], "speed": [0]}
        for position, expected in ((5, False), (6, True), (994, True), (995, False)):
            with self.subTest(position=position):
                state = {"pos": [position], "speed": [0]}
                self.assertEqual(weigh._grip_confirmed(state, held), expected)
                self.assertEqual(weigh._grip_confirmed(held, state), expected)

    def test_prepare_unstable_tare(self):
        self.configure_station()
        noisy = replace(window(2), force_span_n=.31)
        with patch.object(WristScale, "sample", side_effect=[window(2), noisy]):
            reply = self.card.dispatch("prepare", {"confirm": True, "_trace_id": "test"})
        self.assertEqual(reply["code"], "unstable_tare")
        self.assertFalse(reply["moved"])
        self.card.arm.command.assert_not_called()
        self.card.arm.motion_lock.release.assert_called_once()

    def test_prepare_does_not_block_read_or_interrupt(self):
        self.configure_station()
        lock = self.card.arm.motion_lock = threading.Lock()
        sampling = threading.Event()
        result = {}

        def sample(cancel):
            sampling.set()
            if cancel.wait(3):
                raise weigh.MeasurementError("cancelled", "已取消采样")
            return window(2)

        def prepare():
            result.update(self.card.dispatch("prepare", {"confirm": True}))

        with patch.object(WristScale, "sample", side_effect=sample):
            for action, fresh in (("stopmotion", True), ("stop", False)):
                with self.subTest(action=action):
                    self.card.inputs.info.return_value = {"fresh": fresh}
                    sampling.clear()
                    result.clear()
                    worker = threading.Thread(target=prepare)
                    worker.start()
                    try:
                        self.assertTrue(sampling.wait(2))
                        self.assertTrue(self.card.dispatch("read", {})["busy"])
                        for name, args in (("start", {}), ("prepare", {"confirm": True}),
                                           ("reset", {"confirm": True}),
                                           ("weigh", {"target": "pear", "confirm_motion": True})):
                            self.assertEqual(self.card.dispatch(name, args)["code"], "busy")
                        self.assertTrue(lock.locked())
                        reply = self.card.dispatch(action, {})
                    finally:
                        worker.join(3)
                    self.assertFalse(worker.is_alive())
                    self.assertEqual(result["code"], "cancelled")
                    self.assertFalse(lock.locked())
                    self.assertFalse(self.card.dispatch("read", {})["busy"])
                    self.assertEqual(reply["state"], "ready" if fresh else "idle")
                    if action == "stopmotion":
                        self.card.inputs.stop.assert_not_called()
        self.card.inputs.stop.assert_called_once()
        self.card.arm.command.assert_not_called()

    def test_prepare_releases_arm_after_sensor_failure(self):
        self.configure_station()
        lock = self.card.arm.motion_lock = threading.Lock()
        with patch.object(WristScale, "sample", side_effect=[OSError("offline"), window(2), window(2)]):
            self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["code"], "preflight_failed")
            self.assertFalse(lock.locked())
            self.assertEqual(self.card.dispatch("prepare", {"confirm": True})["state"], "ready")
        self.assertFalse(lock.locked())

    def test_label_conflict(self):
        pear = dict(name="pear", position=[0, 0], confidence=.9)
        with self.assertRaises(weigh.MeasurementError) as error:
            weigh._select([pear, dict(pear, name="orange")], "pear")
        self.assertEqual(error.exception.code, "label_conflict")
        self.assertEqual(error.exception.details["conflicting_labels"], ["orange"])

    def test_unknown_parameters_do_not_reset_or_prepare(self):
        self.card._last_job = {"action_id": "saved"}
        for action in ("prepare", "reset"):
            result = self.card.dispatch(action, {"confirm": True, "target": "pear"})
            self.assertEqual(result["code"], "bad_arguments")
        self.assertEqual(self.card._last_job["action_id"], "saved")
        self.card.arm.motion_lock.acquire.assert_not_called()

    def observation_cycle(self):
        cycle = self.start_cycle()
        cycle.station.update(endpoint="arm", camera_serial="cam")
        cycle.item["label"] = "pear"
        cycle.inputs.identity.return_value = {"serial_number": "cam"}
        cycle.inputs.info.return_value = {"fresh": True}
        cycle.arm.status.return_value = {"endpoint": "arm"}
        pose = {"pose": [0] * 6, "idle": True}
        cycle.motion = Mock()
        cycle.motion.move_to_observation.return_value = ([], {}, pose)
        cycle.motion.read.return_value = pose
        cycle.motion.frames.return_value = {}
        return cycle

    @patch.object(weigh, "Transfer")
    @patch.object(weigh, "time")
    @patch.object(weigh.Gripper, "verify")
    def test_gripper_check_precedes_snapshot_and_stale_move_is_blocked(self, verify, clock, transfer):
        cycle = self.observation_cycle()
        clock.monotonic.return_value = 0
        clock.time.return_value = 100

        def slow_check():
            clock.monotonic.return_value = 2

        def capture(*args):
            verify.assert_called_once()
            return {"input_identity": cycle.source, "captured_at": 100,
                    "jpeg": b"photo", "depth_zlib": b"depth", "width": 4, "height": 3,
                    "objects": [dict(name="pear", position=[0, 0], confidence=.9)]}, {
                        "joints": [0] * 7, "pose": [0] * 6}

        verify.side_effect = slow_check
        cycle.motion.capture_at_observation.side_effect = capture
        cycle._observe()
        observation = transfer.call_args.args[2]
        self.assertEqual(observation["metadata"]["arm_endpoint"], "arm")
        self.assertEqual(observation["result"]["input_identity"], {"serial_number": "cam"})
        self.assertEqual(observation["metadata"]["config"], cycle.config)
        self.assertEqual(observation["result"]["observation_id"], cycle.result["observation_id"])
        self.assertTrue(cycle.result["position_normalized"])
        self.assertEqual(cycle.snapshot_time, 2)
        cycle.set_stage("move_to_pick")
        clock.monotonic.return_value = 2 + weigh.MAX_FRAME_AGE + .01
        with self.assertRaises(weigh.MeasurementError) as error:
            cycle.send("rm_movel")
        self.assertEqual(error.exception.code, "stale_scene")
        cycle.arm.command.assert_not_called()

    def test_moved_during_gripper_check(self):
        cycle = self.observation_cycle()
        cycle.motion.read.return_value = {"pose": [.003, 0, 0, 0, 0, 0], "idle": True}
        cycle.motion.retry_feedback.side_effect = lambda sample: sample()
        with self.assertRaises(weigh.MeasurementError) as error:
            cycle._observe()
        self.assertEqual(error.exception.code, "observation_changed")
        cycle.motion.capture_at_observation.assert_not_called()
        cycle.arm.command.assert_not_called()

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
            self.assertFalse(self.card._motion_blocked)
            self.assertFalse(lock.locked())

    def test_invalid_speed_returns_error(self):
        for limit in (0, -5, 101, 3.9, "3.9", "10%", True):
            self.card.safety["max_speed_percent"] = limit
            speed = self.card.get_tool()["configSchema"]["properties"]["speed_percent"]
            self.assertTrue(speed["readOnly"])
            self.assertIn("safety.max_speed_percent", speed["description"])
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
                        kwargs["on_pick_ready"](None)
                    else:
                        self.assertTrue(kwargs["leave_open"])
                    return top

                t.cycle.side_effect = transfer
                t.set_stage.side_effect = events.append

                def confirm_close(*args, **kwargs):
                    cycle.motion.deadline = 0
                    return True

                t.gripper.wait_for_position.side_effect = confirm_close
                self.card._active = cycle
                self.card._worker(cycle)
                status = self.card._last_job["status"]
                self.assertTrue(cycle.result["returned"])
                self.assertEqual(events[:5], ["observe", "move_to_pick", "pick", "place", "return"])
                if error:
                    self.assertEqual(status, "error")
                    self.assertEqual(cycle.result["code"], error)
                    self.assertNotIn("mass_g", cycle.result)
                    t.gripper.move.assert_not_called()
                else:
                    self.assertEqual(status, "completed")
                    self.assertTrue(cycle.finished)
                    self.assertEqual(self.card.dispatch("read", {"action_id": cycle.action_id})["mass_g"], 71.4)
                    self.assertEqual(cycle.result["state"], "completed")
                    self.assertEqual(events[5:], ["close_empty", "finished"])
                    t.gripper.move.assert_called_once_with(0)
                    self.assertEqual(cycle.result["mass_g"], 71.4)

    def test_recovery_blocks_completed_read(self):
        result = dict(object="orange", mass_g=70, ok=True, valid=True, returned=True, gripper_closed=True)
        self.card._last_job = dict(action_id="current", status="completed", result=result)
        self.card._motion_blocked = True
        reply = self.card.dispatch("read", {"action_id": "current"})
        self.assertTrue(reply["recovery_required"])
        self.assertFalse(reply["valid"])
        self.assertNotIn("mass_g", reply)

    def test_read(self):
        result = dict(object="orange", mass_g=70, ok=True, valid=True, returned=True, gripper_closed=True)
        self.card._last_job = dict(action_id="current", status="completed", result=result)
        self.assertEqual(self.card.dispatch("read", {"action_id": "old"})["code"], "unknown_action")
        args = {"action_id": "current"}
        result.update(calibrated=False, scale_source="default", warnings=["uncalibrated"])
        reply = self.card.dispatch("read", args)
        self.assertEqual(reply["state"], "completed")
        self.assertEqual(reply["mass_g"], 70)
        self.assertEqual(reply["warnings"], ["uncalibrated"])
        self.assertIn("orange称重结果为 约 70 克", reply["summary"])
        for key in ("ok", "valid", "returned", "gripper_closed"):
            with patch.dict(result, {key: False}):
                self.assertNotIn("mass_g", self.card.dispatch("read", args))
        self.card._last_job["status"] = "cancelled"
        self.assertNotIn("mass_g", self.card.dispatch("read", args))
