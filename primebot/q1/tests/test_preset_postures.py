"""Unit tests plus opt-in DDS integration on domain 93 (never robot domain 0)."""
import sys
import threading
import time
import unittest
from glob import has_magic
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preset_postures import (BASIC_POSTURES, BODY, MOTIONS, PRESETS, MotionAction,
                             PresetController, PresetPosturesCard, _mode_id)
from preset_robot import (RobotTransport, select_posture, reconcile_action,
                          FULL_IMU, TORSO_ORIENTATION, MC_STATE)


def imu(w=1, x=0, y=0, z=0, covariance=0):
    return NS(orientation=NS(w=w, x=x, y=y, z=z), orientation_covariance=[covariance])


UPRIGHT_TORSO = NS(pose=NS(pose=NS(orientation=imu().orientation)))


class FakeLink:
    """Driver-side stand-in for VendorLink: records requests, answers from a script."""

    def __init__(self, state="ready", replies=None):
        self._state, self.replies = state, list(replies or [])
        self.requests, self.cancelled, self.started, self.closed = [], 0, 0, 0
        self.on_done = None
        self._busy = False

    def start(self):
        self.started += 1

    def close(self):
        self.closed += 1

    def state(self):
        return self._state

    def busy(self):
        return self._busy

    def cancel(self):
        self.cancelled += 1

    def request(self, kind, payload, timeout):
        self.requests.append((kind, payload))
        if self._state != "ready":
            return {"state": "initializing", "mode_request_sent": False,
                    "motion_request_sent": False, "execution_confirmed": False}
        return self.replies.pop(0)


class FakeRobot:
    def __init__(self, mode=1002, status=100, ready=True, upright=True):
        self.mode, self.status, self.ready = mode, status, ready
        self.is_upright = upright
        self.calls = []
        self.last_response = {"code": 0, "state": 1, "reason": 0, "task_id": 123}
        self.cancelled = False

    def check(self):
        if self.cancelled:
            raise RuntimeError("cancelled")

    def query(self):
        self.check()
        return {"value": self.mode, "status": self.status, "switch_ready": self.ready,
                "source": "sdk_rpc", "description": "mode", "native_fresh": True,
                "state_consistent": True, "telemetry_age_s": 0,
                "is_fallen": False, "is_lifted": False, "is_moving": False}

    def services(self):
        return {"GetMcAction": True}

    def upright(self):
        return self.is_upright

    def posture(self):
        return {"upright": self.is_upright, "source": TORSO_ORIENTATION, "age_s": 0}

    def pause(self, _):
        self.check()

    def set_mode(self, mode):
        self.calls.append(("mode", mode))
        self.mode = mode
        return self.last_response

    def preset(self, number, interrupt):
        self.calls.append(("preset", number, interrupt))
        return self.last_response

    def motion(self, name):
        self.calls.append(("motion", name))
        return self.last_response


class PresetTests(unittest.TestCase):
    def test_deployment_context_contains_every_docker_copy_source(self):
        import yaml

        driver = Path(__file__).resolve().parents[1]
        manifest = yaml.safe_load((driver / "driver.yaml").read_text(encoding="utf-8"))
        extras = {(driver / value).resolve().name: (driver / value).resolve()
                  for value in manifest.get("build_context_extras", [])}
        for extra in extras.values():
            self.assertTrue(extra.is_dir(), str(extra))
        for line in (driver / "Dockerfile").read_text(encoding="utf-8").splitlines():
            if not line.startswith("COPY "):
                continue
            tokens = line.split()[1:]
            if any(token.startswith("--from=") for token in tokens):
                continue  # Stage artifacts are not build-context files.
            for source in (token for token in tokens[:-1] if not token.startswith("--")):
                relative = Path(source)
                extra = extras.get(relative.parts[0])
                context_root = extra.parent if extra else driver
                with self.subTest(source=source):
                    if has_magic(source):
                        self.assertTrue(any(path.is_file() for path in context_root.glob(source)),
                                        f"No files match COPY source {source!r}")
                    else:
                        path = context_root / relative
                        self.assertTrue(path.exists(), str(path))

    def test_factory_catalog_and_bumi_card_contract(self):
        card = PresetPosturesCard(FakeLink())
        definition = card.get_tool()
        self.assertEqual((definition["name"], definition["type"], definition["multiInstance"]),
                         ("preset_postures", "actuator", False))
        schema = definition["inputSchema"]
        self.assertEqual(len(PRESETS), 16)
        self.assertEqual(len(MOTIONS), 16)
        movement_actions = set(BASIC_POSTURES) | set(PRESETS) | set(MOTIONS)
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         movement_actions | {"stop_motion", "status"})
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(schema["properties"]["confirm"]["type"], "boolean")
        self.assertNotIn("default", schema["properties"]["confirm"])
        for action in movement_actions:
            self.assertEqual(schema["x-action-params"][action]["params"], ["confirm"])
        for action in ("status", "stop_motion"):
            self.assertEqual(schema["x-action-params"][action]["params"], [])
        conditional = schema["allOf"][0]
        self.assertEqual(set(conditional["if"]["properties"]["action"]["enum"]), movement_actions)
        self.assertEqual(conditional["then"]["required"], ["confirm"])
        self.assertIs(conditional["then"]["properties"]["confirm"]["const"], True)
        # Core waits for a motion until the robot reports it over, not for the SDK receipt.
        completion = schema["x-completion"]
        self.assertEqual(set(completion["actions"]), movement_actions)
        self.assertGreaterEqual(completion["timeout"], 240)
        self.assertEqual(schema["x-resource"], BODY)
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "stop_motion"})
        self.assertEqual(schema["x-hooks"]["on_interrupt_all"], {"action": "stop_motion"})
        self.assertEqual(definition["topic_out"], [])
        self.assertIsNone(card.dispatch("invented_motion", {}))

    def test_every_motion_requires_boolean_confirmation_before_link_contact(self):
        from common.vendor_runtime import DriverBundle
        link = FakeLink()
        bundle = DriverBundle([PresetPosturesCard(link)])
        for action in (*BASIC_POSTURES, *PRESETS, *MOTIONS):
            for args in ({}, {"confirm": False}, {"confirm": None}, {"confirm": "true"},
                         {"confirm": 1}, {"confirm": []}, {"confirm": {}}):
                with self.subTest(action=action, args=args):
                    result = bundle.dispatch("preset_postures", {"action": action, **args})
                    self.assertEqual(result["state"], "rejected")
                    self.assertEqual(result["code"], "CONFIRM_REQUIRED")
                    self.assertIs(result["accepted"], False)
                    self.assertFalse(result["mode_request_sent"])
                    self.assertFalse(result["motion_request_sent"])
                    self.assertNotIn("action_id", result)
        self.assertEqual(link.requests, [])

    def test_initializing_link_neither_sends_nor_queues(self):
        link = FakeLink(state="initializing")
        card = PresetPosturesCard(link)
        for action in (*BASIC_POSTURES, *PRESETS, *MOTIONS):
            with self.subTest(action=action):
                result = card.dispatch(action, {"confirm": True})
                self.assertEqual(result["state"], "initializing")
                self.assertNotIn("action_id", result)
        self.assertIsNone(card._tracking)

    def test_readonly_info_and_lifecycle_do_not_touch_the_robot(self):
        link = FakeLink()
        card = PresetPosturesCard(link)
        for _ in range(20):
            result = card.dispatch("info", {})
            self.assertFalse(result["status_fresh"])
        self.assertEqual(card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(card.dispatch("wave", {"confirm": True})["state"], "idle")
        self.assertEqual(card.dispatch("start", {})["state"], "ready")
        self.assertEqual(link.requests, [])

    def test_accepted_motion_completes_only_when_the_robot_reports_it_and_after_the_reply(self):
        accepted = {"state": "accepted", "accepted": True, "task_id": 7, "tracking": "x"}
        link = FakeLink(replies=[accepted])
        card = PresetPosturesCard(link)
        sent = []
        card._notify = lambda *args, **kw: sent.append(args)
        result = card.dispatch("wave", {"confirm": True})
        action_id = result["action_id"]
        self.assertIsInstance(action_id, MotionAction)
        self.assertEqual(link.requests[0][0], "motion")
        # A second motion while the first runs is refused without contacting the robot.
        self.assertEqual(card.dispatch("cheer", {"confirm": True})["state"], "busy")
        self.assertEqual(len(link.requests), 1)
        # The robot reports the end before the runtime has written the reply: hold it.
        done = ("completed", {"state": "finished", "execution_confirmed": True})
        link.on_done(str(action_id), *done)
        for _ in range(50):
            if sent:
                break
            time.sleep(.01)
        self.assertEqual(sent, [])
        card.response_sent(action_id)
        for _ in range(100):
            if sent:
                break
            time.sleep(.01)
        self.assertEqual(sent, [(str(action_id), "completed", done[1], "preset_postures")])
        self.assertIsNone(card._tracking)

    def test_rejected_or_idle_results_carry_no_action_id(self):
        for reply in ({"state": "rejected", "accepted": False},
                      {"state": "idle", "execution_confirmed": False},
                      {"state": "unknown", "accepted": None}):
            with self.subTest(reply=reply["state"]):
                card = PresetPosturesCard(FakeLink(replies=[reply]))
                result = card.dispatch("stand_up", {"confirm": True})
                self.assertNotIn("action_id", result)
                self.assertIsNone(card._tracking)

    def test_stop_motion_needs_no_confirm_and_sends_nothing_when_idle(self):
        link = FakeLink(replies=[{"state": "accepted"}])
        card = PresetPosturesCard(link)
        self.assertEqual(card.dispatch("stop_motion", {})["state"], "idle")
        self.assertEqual(link.requests, [])
        card._tracking = "running"
        card.dispatch("stop_motion", {})
        self.assertEqual(link.cancelled, 1)
        self.assertEqual(link.requests, [("stop_motion", None)])

    def test_all_documented_presets_prepare_wbc_then_send_once(self):
        for action, (number, _) in PRESETS.items():
            with self.subTest(action=action):
                robot = FakeRobot()
                result = PresetController(robot).execute(action)
                self.assertEqual(robot.calls, [("mode", 1005), ("preset", number, False)])
                self.assertEqual(result["state"], "accepted")
                self.assertFalse(result["execution_confirmed"])

    def test_all_documented_whole_body_motions_prepare_walk(self):
        for action, (name, _) in MOTIONS.items():
            with self.subTest(action=action):
                robot = FakeRobot(1005)
                result = PresetController(robot).execute(action)
                self.assertEqual(robot.calls, [("mode", 1002), ("motion", name)])
                self.assertEqual(result["task_id"], 123)

    def test_no_commands_from_protection_or_nonstanding_modes(self):
        for mode in (1, 2, 201, 1001, 1003, 1007, 1009, 1010, 1014):
            robot = FakeRobot(mode)
            self.assertEqual(PresetController(robot).execute("wave")["state"], "rejected")
            self.assertEqual(robot.calls, [])

    def test_stale_pose_transition_or_not_ready_refuses(self):
        for robot in (FakeRobot(upright=False), FakeRobot(status=200), FakeRobot(ready=False)):
            self.assertEqual(PresetController(robot).execute("wave")["state"], "rejected")
            self.assertEqual(robot.calls, [])

    def test_info_reports_not_ready_without_commanding_hardware(self):
        for robot in (FakeRobot(ready=False), FakeRobot(upright=False), FakeRobot(2)):
            result = PresetController(robot).execute("info")
            self.assertEqual(result["state"], "not_ready")
            self.assertEqual(robot.calls, [])

    def test_missing_pose_is_unknown_not_nonstanding(self):
        result = PresetController(FakeRobot(upright=None)).execute("info")
        self.assertIsNone(result["standing"])
        self.assertEqual(result["state"], "not_ready")
        self.assertIn("数据缺失", result["message"])

    def test_high_level_pose_fallback_and_freshness(self):
        self.assertTrue(select_posture({TORSO_ORIENTATION: (10, UPRIGHT_TORSO)}, 10.1)["upright"])
        self.assertIsNone(select_posture({TORSO_ORIENTATION: (9, UPRIGHT_TORSO)}, 10)["upright"])
        self.assertIsNone(select_posture({TORSO_ORIENTATION: (11, UPRIGHT_TORSO)}, 10)["upright"])
        samples = {FULL_IMU: (10, imu(covariance=-1)), TORSO_ORIENTATION: (10, UPRIGHT_TORSO)}
        self.assertEqual(select_posture(samples, 10)["source"], TORSO_ORIENTATION)
        samples[FULL_IMU] = (10, imu(w=0, x=1))
        self.assertFalse(select_posture(samples, 10)["upright"])

    def test_rpc_default_flag_requires_fresh_matching_native_state(self):
        rpc = FakeRobot(ready=False).query()
        state = {"action": FakeRobot().query(), "is_fallen": False,
                 "is_lifted": False, "is_moving": False}
        result = reconcile_action(rpc, (10, state), 10.1)
        self.assertTrue(result["switch_ready"])
        self.assertFalse(result["rpc_switch_ready"])
        self.assertEqual(result["switch_ready_source"], MC_STATE)
        for sample in (None, (9, state), (11, state)):
            self.assertFalse(reconcile_action(rpc, sample, 10)["switch_ready"])
        for key, value in (("value", 1005), ("status", 200)):
            different = {**state, "action": {**state["action"], key: value}}
            self.assertFalse(reconcile_action(rpc, (10, different), 10)["switch_ready"])
        state["action"]["switch_ready"] = False
        self.assertFalse(reconcile_action({**rpc, "switch_ready": True}, (10, state), 10)["switch_ready"])

    def test_native_fall_lift_or_motion_prevents_command(self):
        for key in ("is_fallen", "is_lifted", "is_moving"):
            robot = FakeRobot()
            original = robot.query
            robot.query = lambda: {**original(), key: True}
            self.assertEqual(PresetController(robot).execute("wave")["state"], "rejected")
            self.assertEqual(robot.calls, [])

    def test_rpc_ready_cannot_authorize_without_fresh_matching_native_state(self):
        for action in ("wave", "boxing"):
            for kind in ("missing", "stale", "future", "mismatch"):
                with self.subTest(action=action, native=kind):
                    robot = FakeRobot(1005)
                    rpc = robot.query()
                    native = {"action": dict(rpc), "is_fallen": False,
                              "is_lifted": False, "is_moving": False}
                    if kind == "mismatch":
                        native["action"]["value"] = 1002
                    stamp = {"missing": None, "stale": 9.499, "future": 10.001,
                             "mismatch": 10}[kind]
                    sample = None if stamp is None else (stamp, native)
                    info = reconcile_action(rpc, sample, 10)
                    robot.query = lambda: dict(info)
                    controller = PresetController(robot)
                    result = controller.execute(action)
                    self.assertEqual(result["state"], "rejected")
                    self.assertFalse(result["mode_request_sent"])
                    self.assertFalse(result["motion_request_sent"])
                    self.assertEqual(controller.execute("info")["state"], "not_ready")
                    self.assertEqual(robot.calls, [])
                    if kind != "mismatch":
                        self.assertIs(info["native_fresh"], False)
                        for key in ("state_consistent", "telemetry_age_s", "is_fallen",
                                    "is_lifted", "is_moving"):
                            self.assertIsNone(info[key])

    def test_unknown_or_nonboolean_native_safety_flags_block_motion(self):
        for action in ("wave", "boxing"):
            for key in ("is_fallen", "is_lifted", "is_moving"):
                for value in ("missing", None, True, 0, 1):
                    with self.subTest(action=action, flag=key, value=value):
                        robot = FakeRobot(1005)
                        info = robot.query()
                        if value == "missing":
                            del info[key]
                        else:
                            info[key] = value
                        robot.query = lambda: dict(info)
                        controller = PresetController(robot)
                        self.assertEqual(controller.execute(action)["state"], "rejected")
                        self.assertEqual(controller.execute("info")["state"], "not_ready")
                        self.assertEqual(robot.calls, [])

    def test_unknown_consistency_freshness_or_invalid_age_never_authorizes(self):
        cases = [(key, value) for key in ("state_consistent", "native_fresh")
                 for value in ("missing", None, False)]
        cases += [("telemetry_age_s", value) for value in ("missing", None, -.001, .501)]
        for key, value in cases:
            with self.subTest(key=key, value=value):
                robot = FakeRobot(1005)
                info = robot.query()
                if value == "missing":
                    del info[key]
                else:
                    info[key] = value
                robot.query = lambda: dict(info)
                controller = PresetController(robot)
                self.assertEqual(controller.execute("wave")["state"], "rejected")
                self.assertEqual(controller.execute("info")["state"], "not_ready")
                self.assertEqual(robot.calls, [])

    def test_waiting_for_posture_reages_native_state_before_any_action(self):
        for action in ("wave", "boxing", *BASIC_POSTURES, "info"):
            with self.subTest(action=action):
                robot = FakeRobot(1005, upright=action != "stand_up")
                original_query, original_posture = robot.query, robot.posture
                robot.query = lambda: {**original_query(), "telemetry_age_s": .25}
                clock = [10.0]

                def wait_for_posture():
                    clock[0] += .251
                    return original_posture()

                robot.posture = wait_for_posture
                with patch("preset_postures.time.monotonic", side_effect=lambda: clock[0]):
                    result = PresetController(robot).execute(action)
                self.assertEqual(result["state"], "not_ready" if action == "info" else "rejected")
                self.assertFalse(result["mode_request_sent"])
                self.assertFalse(result["motion_request_sent"])
                self.assertEqual(robot.calls, [])

    def test_invalid_posture_age_blocks_standing_actions_and_readiness(self):
        for age in (None, -.001, .501):
            with self.subTest(age=age):
                robot = FakeRobot(1005)
                robot.posture = lambda: {"upright": True, "source": TORSO_ORIENTATION, "age_s": age}
                controller = PresetController(robot)
                self.assertEqual(controller.execute("wave")["state"], "rejected")
                self.assertEqual(controller.execute("info")["state"], "not_ready")
                self.assertEqual(robot.calls, [])

    def test_native_state_changes_after_mode_switch_prevent_followup_motion(self):
        cases = ({"native_fresh": False}, {"state_consistent": None},
                 {"telemetry_age_s": .501}, {"is_fallen": None},
                 {"is_lifted": True}, {"is_moving": True})
        for action, initial, target in (("wave", 1002, 1005), ("boxing", 1005, 1002)):
            for change in cases:
                with self.subTest(action=action, change=change):
                    robot = FakeRobot(initial)
                    original = robot.query
                    robot.query = lambda: {**original(), **(change if robot.calls else {})}
                    result = PresetController(robot).execute(action)
                    self.assertEqual(result["state"], "unknown")
                    self.assertTrue(result["mode_request_sent"])
                    self.assertFalse(result["motion_request_sent"])
                    self.assertEqual(robot.calls, [("mode", target)])

    def test_ground_recovery_allows_fallen_but_not_unknown_lift_or_movement(self):
        for action in ("stand_up", "store_default"):
            for blocked_flag in (None, "is_lifted", "is_moving"):
                with self.subTest(action=action, blocked_flag=blocked_flag):
                    robot = FakeRobot(0, upright=False)
                    info = {**robot.query(), "is_fallen": True}
                    if blocked_flag:
                        info[blocked_flag] = None
                    robot.query = lambda: dict(info)
                    result = PresetController(robot).execute(action)
                    self.assertEqual(result["state"], "rejected" if blocked_flag else "accepted")
                    self.assertEqual(robot.calls, [] if blocked_flag else
                                     [("mode", BASIC_POSTURES[action][0])])
        for action in ("lie_face_up", "lie_face_down"):
            robot = FakeRobot(1005)
            info = {**robot.query(), "is_fallen": True}
            robot.query = lambda: dict(info)
            self.assertEqual(PresetController(robot).execute(action)["state"], "rejected")
            self.assertEqual(robot.calls, [])

    def test_age_precision_does_not_round_an_expiring_sample_back_to_fresh(self):
        robot = FakeRobot(1005)
        rpc = robot.query()
        native = {"action": rpc, "is_fallen": False, "is_lifted": False, "is_moving": False}
        info = reconcile_action(rpc, (9.5006, native), 10)
        robot.query = lambda: dict(info)
        # Rounding .4994 down to .499 would wrongly authorize after this wait.
        with patch("preset_postures.time.monotonic", side_effect=[10, 10.0007]):
            result = PresetController(robot).execute("wave")
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(robot.calls, [])
        self.assertAlmostEqual(select_posture({TORSO_ORIENTATION: (9.5006, UPRIGHT_TORSO)}, 10)["age_s"], .4994)

    def test_only_readonly_rpc_timeout_is_retried(self):
        from types import SimpleNamespace as NS
        transport = RobotTransport.__new__(RobotTransport)
        transport.types = {"GetMcAction": NS(Request=lambda: NS(request=NS(header=NS(stamp=None))))}
        transport.node = Mock()
        transport.pause = Mock()
        transport.common = None
        response = NS(header=NS(code=0), info=NS(current_action=NS(value=1002),
                      status=NS(value=100), switch_ready=False, source="", action_desc="walk"))
        transport.rpc = Mock(side_effect=[TimeoutError("first reply lost"), response])
        self.assertEqual(transport.query()["value"], 1002)
        self.assertEqual(transport.rpc.call_count, 2)
        transport.rpc = Mock(side_effect=TimeoutError("motion reply lost"))
        with self.assertRaises(TimeoutError):
            transport._send("SetMcPresetMotion", object())
        transport.rpc.assert_called_once()

    def test_rpc_error_or_cancellation_is_not_retried(self):
        from types import SimpleNamespace as NS
        transport = RobotTransport.__new__(RobotTransport)
        transport.types = {"GetMcAction": NS(Request=lambda: NS(request=NS(header=NS(stamp=None))))}
        transport.node = Mock()
        transport.rpc = Mock(side_effect=RuntimeError("cancelled"))
        with self.assertRaises(RuntimeError):
            transport.query()
        transport.rpc.assert_called_once()

    def test_status_discovery_and_missing_rpc_reply_share_worker_deadline(self):
        for service_ready in (False, True):
            with self.subTest(service_ready=service_ready):
                now = [100.0]

                def spin_once(node, timeout_sec):
                    now[0] += timeout_sec

                transport = RobotTransport.__new__(RobotTransport)
                transport.deadline = 102.25
                transport.cancelled = threading.Event()
                transport.rclpy = Mock(spin_once=spin_once)
                transport.node = Mock()
                transport.types = {"GetMcAction": Mock()}
                client = Mock()
                client.service_is_ready.return_value = service_ready
                future = client.call_async.return_value
                future.done.return_value = False
                transport.clients = {"GetMcAction": client}
                transport.matched = set()
                with patch("preset_robot.time.monotonic", side_effect=lambda: now[0]):
                    result = PresetController(transport).execute("info")
                self.assertEqual(result["state"], "unavailable")
                self.assertAlmostEqual(now[0], transport.deadline)
                self.assertEqual(client.call_async.call_count, int(service_ready))
                if service_ready:
                    client.remove_pending_request.assert_called_once_with(future)

    def test_header_error_rejects_even_with_running_state(self):
        robot = FakeRobot(1005)
        robot.last_response.update(code=1, state=400, reason=15)
        result = PresetController(robot).execute("wave")
        self.assertEqual(result["state"], "rejected")
        self.assertFalse(result["accepted"])
        self.assertEqual(len(robot.calls), 1)

    def test_running_ack_is_not_completion(self):
        robot = FakeRobot(1005)
        robot.last_response["state"] = 400
        result = PresetController(robot).execute("wave")
        self.assertTrue(result["accepted"])
        self.assertFalse(result["execution_confirmed"])

    def test_cancel_during_mode_change_prevents_motion(self):
        robot = FakeRobot()
        original = robot.set_mode

        def cancel_after_mode(mode):
            reply = original(mode)
            robot.cancelled = True
            return reply

        robot.set_mode = cancel_after_mode
        result = PresetController(robot).execute("wave")
        self.assertEqual(robot.calls, [("mode", 1005)])
        self.assertFalse(result["motion_request_sent"])

    def test_external_mode_change_prevents_motion(self):
        robot = FakeRobot()
        robot.pause = lambda _: setattr(robot, "mode", 2)
        result = PresetController(robot).execute("wave")
        self.assertEqual(robot.calls, [("mode", 1005)])
        self.assertEqual(result["state"], "unknown")

    def test_unconfirmed_mode_does_not_send_motion(self):
        robot = FakeRobot()
        robot.set_mode = lambda mode: robot.last_response
        with patch("preset_postures.time.monotonic", side_effect=[0, 0, 0, 0, 7]):
            result = PresetController(robot).execute("wave")
        self.assertFalse(result["motion_request_sent"])
        self.assertEqual(robot.calls, [])

    def test_lost_motion_response_never_retries(self):
        robot = FakeRobot(1005)

        def lost_response(*args):
            robot.calls.append(args)
            raise TimeoutError("lost")

        robot.preset = lost_response
        result = PresetController(robot).execute("wave")
        self.assertEqual(len(robot.calls), 1)
        self.assertEqual(result["state"], "unknown")
        self.assertIsNone(result["accepted"])

    def test_stop_motion_interrupts_even_while_moving(self):
        robot = FakeRobot(1005)
        original = robot.query
        robot.query = lambda: {**original(), "is_moving": True}
        result = PresetController(robot).execute("stop_motion")
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(robot.calls, [("preset", 0, True)])
        robot = FakeRobot(1003)
        robot.query = lambda: {**FakeRobot(1003).query(), "is_moving": True}
        PresetController(robot).execute("stop_motion")
        self.assertEqual(robot.calls, [("mode", 1002)])
        robot = FakeRobot(1002)
        self.assertEqual(PresetController(robot).execute("stop_motion")["state"], "idle")
        robot = FakeRobot(2)
        self.assertEqual(PresetController(robot).execute("stop_motion")["state"], "rejected")
        for robot in (FakeRobot(1002), FakeRobot(2)):
            self.assertEqual(robot.calls, [])

    def test_info_is_readonly(self):
        robot = FakeRobot(1005)
        PresetController(robot).execute("info")
        self.assertEqual(robot.calls, [])

    def test_quaternion_validation(self):
        self.assertIs(select_posture({FULL_IMU: (10, imu(w=2))}, 10)["upright"], True)
        self.assertIs(select_posture({FULL_IMU: (10, imu(x=1))}, 10)["upright"], False)
        for sample in (imu(w=0), imu(covariance=-1), imu(w=float("nan"))):
            self.assertIsNone(select_posture({FULL_IMU: (10, sample)}, 10)["upright"])

    def test_mode_id_falls_back_to_description_when_value_is_zero(self):
        self.assertEqual(_mode_id({"value": 1002, "description": "BIPED_CUSTOM_UPPER"}), 1002)
        self.assertEqual(_mode_id({"value": 1014, "description": "unknown"}), 1014)
        self.assertEqual(_mode_id({"value": 1012, "description": "obstacle"}), 1012)
        self.assertEqual(_mode_id({"value": 0, "description": "BIPED_CUSTOM_UPPER"}), 1014)
        self.assertEqual(_mode_id({"value": 0, "description": "BIPED_WALK_RUN"}), 1002)
        self.assertEqual(_mode_id({"value": 0, "description": "UNKNOWN_MODE"}), 0)

    def test_switch_replay_mode_already_in_mode_and_description_fallback(self):
        robot = FakeRobot(1014)
        result = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(result["state"], "ready")
        self.assertTrue(result["already_in_mode"])
        self.assertTrue(result["execution_confirmed"])
        self.assertFalse(result["mode_request_sent"])
        self.assertEqual(robot.calls, [])

        robot = FakeRobot(0)
        original_query = robot.query
        robot.query = lambda: {**original_query(), "description": "BIPED_CUSTOM_UPPER"}
        result = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(result["state"], "ready")
        self.assertTrue(result["already_in_mode"])
        self.assertEqual(result["mode_value"], 1014)
        self.assertEqual(robot.calls, [])

        robot = FakeRobot(0)
        desc = ["BIPED_WALK_RUN"]

        def set_mode_desc(mode):
            robot.calls.append(("mode", mode))
            desc[0] = "BIPED_CUSTOM_UPPER" if mode == 1014 else "BIPED_WALK_RUN"
            return robot.last_response

        robot.set_mode = set_mode_desc
        robot.query = lambda: {**FakeRobot(0).query(), "description": desc[0]}
        result = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(result["state"], "ready")
        self.assertEqual(result["mode_value"], 1014)
        self.assertTrue(result["execution_confirmed"])
        self.assertTrue(result["mode_request_sent"])
        self.assertEqual(robot.calls, [("mode", 1014)])

    def test_switch_replay_mode_two_step_from_wbc_and_rejects_obstacle_or_invalid_target(self):
        robot = FakeRobot(1005)
        result = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(robot.calls, [("mode", 1002), ("mode", 1014)])
        self.assertEqual(result["state"], "ready")
        self.assertTrue(result["accepted"])
        self.assertEqual(result["mode"], "BIPED_CUSTOM_UPPER")
        self.assertEqual(result["mode_value"], 1014)
        self.assertEqual(result["previous_mode"], "BIPED_WHOLE_BODY_CTRL")
        self.assertTrue(result["execution_confirmed"])
        self.assertTrue(result["mode_request_sent"])
        self.assertFalse(result["motion_request_sent"])

        robot = FakeRobot(1014)
        back = PresetController(robot).switch_replay_mode(1002)
        self.assertEqual(robot.calls, [("mode", 1002)])
        self.assertEqual(back["state"], "ready")
        self.assertEqual(back["mode"], "BIPED_WALK_RUN")

        robot = FakeRobot(1012)
        obstacle = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(obstacle["state"], "rejected")
        self.assertIs(obstacle["accepted"], False)
        self.assertFalse(obstacle["mode_request_sent"])
        self.assertEqual(robot.calls, [])

        for mode, target in ((1002, 1005), (2, 1014), (1001, 1002)):
            with self.subTest(mode=mode, target=target):
                robot = FakeRobot(mode)
                rejected = PresetController(robot).switch_replay_mode(target)
                self.assertEqual(rejected["state"], "rejected")
                self.assertIs(rejected["accepted"], False)
                self.assertFalse(rejected["mode_request_sent"])
                self.assertEqual(robot.calls, [])

    def test_switch_replay_mode_handles_interrupt_rejection_and_unready_timeout(self):
        robot = FakeRobot(1005)
        robot.pause = lambda _: setattr(robot, "mode", 2)
        interrupted = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(robot.calls, [("mode", 1002)])
        self.assertEqual(interrupted["state"], "unknown")
        self.assertIsNone(interrupted["accepted"])
        self.assertTrue(interrupted["mode_request_sent"])
        self.assertFalse(interrupted["execution_confirmed"])

        for status, ready in ((200, True), (100, False)):
            with self.subTest(status=status, ready=ready):
                robot = FakeRobot(1002)
                clock = [0.0]

                def set_mode_unready(mode):
                    robot.calls.append(("mode", mode))
                    robot.mode, robot.status, robot.ready = mode, status, ready
                    return robot.last_response

                robot.set_mode = set_mode_unready
                robot.pause = lambda _: clock.__setitem__(0, clock[0] + 3.5)
                with patch("preset_postures.time.monotonic", side_effect=lambda: clock[0]):
                    timed_out = PresetController(robot).switch_replay_mode(1014)
                self.assertEqual(robot.calls, [("mode", 1014)])
                self.assertEqual(timed_out["state"], "unknown")
                self.assertIsNone(timed_out["accepted"])
                self.assertTrue(timed_out["mode_request_sent"])
                self.assertFalse(timed_out["execution_confirmed"])

        robot = FakeRobot(1002)
        robot.last_response = {"code": 1, "state": 1, "reason": 5, "task_id": 0}
        rejected = PresetController(robot).switch_replay_mode(1014)
        self.assertEqual(robot.calls, [("mode", 1014)])
        self.assertEqual(rejected["state"], "rejected")
        self.assertIs(rejected["accepted"], False)
        self.assertTrue(rejected["mode_request_sent"])


if __name__ == "__main__":
    unittest.main()
