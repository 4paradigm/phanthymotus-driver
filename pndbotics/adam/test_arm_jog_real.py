"""Exercise the actual Workbench -> bundle -> ArmControlPlugin path, without DDS."""
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from arm_jog import ArmJogPlugin, CARD, REAL_CONTROL, configured_jog_mode
from device import ArmControlPlugin
from test_arm_jog import adam_joint_definitions, lowstate
from test_arm_jog_sdk import SharedJogFixture


WORKBENCH_BRIDGE = """
const {fixture} = require('./test_arm_jog_workbench.cjs');
const input = require('node:readline').createInterface({input:process.stdin});
let f;
input.on('line', async line => {
  const msg = JSON.parse(line);
  if (msg.html) f = fixture(msg.html.split('<script>')[1].split('</script>')[0]);
  else {
    const before = f.calls.length;
    await f.respond(msg.result);
    if (msg.press && f.calls.length === before && !f.get(msg.press).disabled) {
      f.get(msg.press).click();
    } else msg.press = null;
    await f.advance(120);
    if (f.calls.length === before) f.poll();
    if (f.calls.length !== before + 1) throw Error('expected one request');
  }
  console.log(JSON.stringify({press:msg.press, args:f.calls.at(-1).args, actual:f.get('actual').textContent}));
});
"""

class ArmJogRealTests(SharedJogFixture):
    expose_arm = True

    def begin(self):
        self.owner = self.prepare()
        self.tick()
        return self.owner

    def jog(self, seq=1, delta=1, joint="right_elbow"):
        return self.card.dispatch("jog", dict(session_id=self.owner, seq=seq, joint=joint, delta_deg=delta))

    def renew(self, seq):
        return self.card.dispatch("renew", {"session_id": self.owner, "seq": seq})

    def test_shared_instance_resource_and_mutual_exclusion(self):
        arm = self.bundle._tool_map["arm_control"]
        self.assertIsInstance(arm, ArmControlPlugin)
        self.assertIs(self.card._control, arm)
        self.assertIs(self.card._lock, arm._lock)
        self.assertIsNone(self.card._thread)
        self.assertIs(self.bundle._tool_map["waist_control"]._control, arm)
        self.assertIs(self.bundle._tool_map["head_control"]._control, arm)
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(schema["x-resource"], arm.get_tool()["inputSchema"]["x-resource"])
        self.assertEqual(schema["properties"]["joint"]["enum"], ["right_elbow"])
        self.assertEqual(schema["properties"]["delta_deg"]["enum"], [-1, 1])
        self.assertEqual(set(schema["x-action-params"]), set(schema["properties"]["action"]["enum"]))
        self.begin()
        for name, action, args in (("arm_control", "set_elbow", {"bend_deg": -25}),
                                   ("head_control", "set_angles", {"yaw_deg": 1}),
                                   ("waist_control", "set_angles", {"roll_deg": 1})):
            reply = self.bundle.dispatch(name, {"action": action, **args})
            self.assertEqual(reply["code"], "RESOURCE_BUSY")
        self.assertEqual(self.card.dispatch("prepare", {})["code"], "resource_busy")
        self.assertEqual(self.card.dispatch("stop", {"session_id": "other"})["code"], "invalid_session")
        self.assertTrue(self.jog()["success"])
        self.assertEqual(self.bundle.dispatch("arm_control", {"action": "stop"})["state"], "stopping")
        self.assertEqual(self.jog(seq=2)["code"], "invalid_session")
        self.assertEqual(self.info()["control_authority"], "release_pending")
        self.writer_factory.assert_not_called()

    def test_raw_motion_already_in_progress_prevents_jog_takeover(self):
        self.approve()
        self.tick()
        with self.arm._lock:
            self.arm._stage_targets({"neckYaw": 0.1})
        self.assertFalse(self.info()["motion_available"])
        self.assertEqual(self.card.dispatch("prepare", {})["code"], "resource_busy")
        self.assertEqual(self.arm._target_q, {15: 0.1})
        self.arm._active = self.arm._streaming = False

    def test_no_motion_when_disabled_or_without_site_settings(self):
        for enabled, blocker in [(False, "motion_disabled"), (True, "vendor_adapter_unavailable")]:
            card = ArmJogPlugin({"mode": REAL_CONTROL, "enable_real_motion": enabled},
                                *adam_joint_definitions(), arm_control=self.arm)
            self.assertEqual(card.dispatch("prepare", {})["code"], blocker)
            self.assertEqual(card.get_tool()["inputSchema"]["x-workbench"]["actions"], ["open", "info", "stop"])
        self.assertEqual(self.frames, [])

    def test_real_profile_still_excludes_other_controllers_and_non_boolean_flags(self):
        plugins = self.config["plugins"]
        self.assertEqual(configured_jog_mode(self.config), REAL_CONTROL)
        for name in ("loco", "hand", "motion", "tracking_motion"):
            plugins[name]["enabled"] = True
            with self.assertRaisesRegex(ValueError, "requires disabling motion plugins"):
                configured_jog_mode(self.config)
            plugins[name]["enabled"] = False
        plugins["arm_jog"]["enable_real_motion"] = "true"
        with self.assertRaisesRegex(ValueError, "must be boolean"):
            configured_jog_mode(self.config)

    def test_policy_must_distinguish_one_degree_from_no_motion(self):
        for key, value in (("max_step_rad", math.radians(0.5)), ("arrival_position_rad", math.radians(1))):
            policy = dict(self.sdk_config["motion_policy"], **{key: value})
            card = ArmJogPlugin(dict(self.config["plugins"]["arm_jog"],
                                     official_sdk=dict(self.sdk_config, motion_policy=policy)),
                                *adam_joint_definitions(), arm_control=self.arm)
            self.assertEqual(card.dispatch("prepare", {})["code"], "one_degree_unsupported")
        self.assertEqual(self.frames, [])

    def test_session_sequence_joint_step_and_limits(self):
        self.pose = self.pose[:27] + (math.radians(11.5),) + self.pose[28:]
        self.begin()
        for joint in ("right_wrist_roll", "left_elbow"):
            self.assertEqual(self.jog(joint=joint)["code"], "invalid_input")
        for delta in (True, None, "1", 0, 0.5, -2, float("nan"), float("inf")):
            self.assertEqual(self.jog(delta=delta)["code"], "invalid_input")
        self.assertEqual(self.jog()["code"], "joint_limit")
        self.assertEqual(self.renew(1)["control_state"], "READY")
        self.assertEqual(self.jog(delta=-1)["code"], "stale_request")
        self.assertTrue(self.jog(seq=2, delta=-1)["success"])
        self.assertEqual(self.jog(seq=3)["code"], "not_ready")
        self.assertEqual(len(self.frames), 2)

    def test_hold_comes_from_acquisition_not_driver_start(self):
        self.tick()
        self.pose = (0.2,) + self.pose[1:]
        self.begin()
        self.assertEqual(tuple(m.q for m in self.frames[0].motor_cmd), self.pose)
        self.jog()
        self.tick((0.3,) + self.pose[1:])
        self.assertEqual(self.info()["fault_code"], "non_target_motion")
        self.assertEqual(len(self.frames), 2)

    def test_feedback_loss_cancels_without_another_frame(self):
        self.begin()
        self.jog()
        self.now += 0.3
        self.arm._write_command(0.02)
        self.assertEqual(self.info()["fault_code"], "feedback_stale")
        self.assertIsNone(self.info()["joints"]["right_elbow"]["measured_deg"])
        self.assertEqual(len(self.frames), 2)
        self.publisher.Close.assert_called_once_with()

    def test_lease_timeout_with_fresh_feedback(self):
        self.begin()
        self.jog()
        for _ in range(41):
            self.tick()
        self.assertEqual(self.info()["fault_code"], "session_timeout")
        self.assertEqual(self.renew(3)["code"], "invalid_session")
        self.publisher.Close.assert_called_once_with()

    def test_permission_loss_cuts_output_immediately(self):
        self.begin()
        self.jog()
        self.approval.unlink()
        self.tick()
        self.assertEqual(self.info()["fault_code"], "authority_lost")
        self.assertEqual(len(self.frames), 2)
        self.assertEqual(self.renew(3)["code"], "invalid_session")

    def test_false_write_never_counts_as_motion_or_arrival(self):
        self.begin()
        self.publisher.Write.side_effect = None
        self.publisher.Write.return_value = False
        self.assertEqual(self.jog(), {"success": False, "code": "write_failed"})
        self.tick()
        self.assertEqual(self.info()["fault_code"], "write_failed")
        self.assertFalse(self.info()["measured_arrival"])
        self.assertEqual(self.arm.dispatch("info", {})["writes"], 1)
        self.publisher.Close.assert_called_once_with()

    def test_motion_timeout_when_only_command_reaches_target(self):
        self.begin()
        self.jog()
        for i in range(205):
            if i % 20 == 0:
                self.renew(i + 2)
            self.tick()
        self.assertEqual(self.info()["fault_code"], "motion_timeout")
        self.assertFalse(self.info()["measured_arrival"])

    def test_lost_dds_match_prevents_a_single_jog_frame(self):
        self.begin()
        self.publisher.IsMatched.return_value = False
        self.assertEqual(self.jog()["code"], "write_failed")
        self.assertEqual(len(self.frames), 1)
        self.assertEqual(self.info()["control_state"], "FAULT")

    def test_stop_before_initial_hold_cannot_start_the_writer(self):
        owner = self.prepare()
        self.card.dispatch("stop", {"session_id": owner})
        self.tick()
        self.assertEqual(self.frames, [])
        self.assertFalse(self.info()["control_released"])
        self.assertEqual(self.info()["handoff_state"], "stream_closed")
        self.publisher.Close.assert_called_once_with()

    def test_release_timeout_keeps_resource_locked(self):
        self.begin()
        self.card.dispatch("stop", {"session_id": self.owner})
        for _ in range(130):
            self.tick()
        count = len(self.frames)
        self.assertEqual(self.info()["release_error"], "release_unconfirmed")
        self.assertEqual(self.arm.dispatch("set_elbow", {"bend_deg": -20})["code"], "RESOURCE_BUSY")
        self.tick()
        self.assertEqual(len(self.frames), count)
        self.publisher.Close.assert_called_once_with()

    def test_card_stop_cancels_session_and_retains_lock_until_handoff(self):
        self.begin()
        self.assertTrue(self.jog()["write_confirmed"])
        self.assertEqual(self.card.dispatch("stop", {})["control_state"], "STOPPING")
        self.assertEqual(self.renew(2)["code"], "feedback_stopped")
        self.assertIsNone(self.card._real.session_id)
        for _ in range(80):
            self.tick()
        self.approve("stop_stream")
        self.tick()
        self.assertEqual(self.info()["handoff_state"], "stream_closed")
        self.assertEqual(self.arm.dispatch("set_elbow", {"bend_deg": -20})["code"], "RESOURCE_BUSY")
        self.approve("released")
        self.tick()
        self.assertTrue(self.info()["control_released"])
        self.assertIsNone(self.arm._jog)
        self.assertFalse(self.arm._state_ready.is_set())
        self.tick()
        self.assertIsNone(self.arm._ready_error())
        self.writer_factory.assert_not_called()

    def test_moving_feedback_and_replayed_tick_cannot_confirm_arrival(self):
        self.begin()
        self.jog()
        for i in range(105):
            if i % 20 == 0:
                self.renew(i + 2)
            self.tick()
        self.assertTrue(self.info()["command_generated"])
        self.assertFalse(self.info()["measured_arrival"])
        for i in range(12):
            self.now += 0.02
            self.reader.sample = lowstate(self.sequence + 1)
            self.sequence += 1
            for index, motor in enumerate(self.reader.sample.motor_state):
                motor.q = self.frames[-1].motor_cmd[index].q
                motor.dq = 0.2 if index == 27 else 0.0
            self.arm._read_feedback()
            self.arm._write_command(0.02)
        self.assertFalse(self.info()["measured_arrival"])
        self.reader.sample.motor_state[27].dq = 0
        for _ in range(10):
            self.now += 0.02
            self.arm._read_feedback()
            self.arm._write_command(0.02)
        self.assertFalse(self.info()["measured_arrival"])

    def test_driver_builds_just_one_lowcmd_writer(self):
        import main
        reader = Mock()
        tick = 0

        def read(timeout):
            nonlocal tick
            tick += 1
            message = lowstate(tick)
            for index, motor in enumerate(message.motor_state):
                motor.q = self.frames[-1].motor_cmd[index].q if self.frames else self.pose[index]
                motor.dq = 0.0
            return message

        reader.Read.side_effect = read
        subscriber = Mock(return_value=reader)
        publisher = Mock(return_value=self.publisher)
        idl = SimpleNamespace(LowState_=object(), LowCmd_=object(), HandState_=object(), HandCmd_=object())
        modules = {"pndbotics_sdk_py.core.channel": SimpleNamespace(
            ChannelFactoryInitialize=Mock(), ChannelSubscriber=subscriber, ChannelPublisher=publisher),
            "pndbotics_sdk_py.idl.pnd_adam.msg.dds_": idl, "rclpy": None}
        def serve():
            # Use the production readers, writer loop and acknowledgement
            # condition. Only the SDK, site file and HTTP listener are fixtures.
            bundle = main._bundle
            card = bundle._tool_map[CARD]
            arm = bundle._tool_map["arm_control"]
            self.assertIs(card._control, arm)
            self.assertTrue(arm._state_ready.wait(1.0))
            self.approve(instance=card.dispatch("info", {})["approval_instance"])
            self.assertEqual(self.frames, [])
            owner = bundle.dispatch(CARD, {"action": "prepare"})["session_id"]
            deadline = time.monotonic() + 1
            while card.dispatch("info", {})["initial_hold_pending"] and time.monotonic() < deadline:
                time.sleep(0.005)
            with patch.object(arm, "jog_relative", wraps=arm.jog_relative) as jog:
                reply = bundle.dispatch(CARD, {"action": "jog", "session_id": owner, "seq": 1,
                                               "joint": "right_elbow", "delta_deg": 1})
                self.assertTrue(reply.get("write_confirmed"), reply)
                self.assertFalse(reply["measured_arrival"])
                jog.assert_called_once_with(card._real, 1)
            self.assertEqual(arm._writes, len(self.frames))
            self.assertEqual(bundle.dispatch(CARD, {"action": "stop", "session_id": owner})["control_state"],
                             "STOPPING")

        with (patch.dict(sys.modules, modules), patch.object(main, "_load_config", return_value=self.config),
              patch.object(main, "_bundle", None), patch.object(main, "_start_registration"),
              patch.object(main.signal, "signal"), patch.object(main, "ThreadingHTTPServer") as server,
              patch.object(sys, "argv", ["main.py", "eno1"])):
            server.return_value.serve_forever.side_effect = serve
            main.main()
            server.return_value.serve_forever.assert_called_once_with()
        subscriber.assert_called_once_with("rt/lowstate", idl.LowState_)
        publisher.assert_called_once_with("rt/lowcmd", idl.LowCmd_)
        self.publisher.Close.assert_called_once_with()

    @unittest.skipUnless(shutil.which("node"), "requires Node to run the Workbench script")
    def test_actual_web_buttons_call_the_shared_arm_writer_and_read_measured_arrival(self):
        self.approve()
        self.tick()
        with patch.object(self.arm, "start", return_value=None):
            page = self.bundle.dispatch(CARD, {"action": "open"})
        # Execute the script returned by open using the same MessagePort fixture
        # as the browser contract tests. Only transport and device I/O are fake.
        with (subprocess.Popen(["node", "-e", WORKBENCH_BRIDGE], cwd=Path(__file__).parent,
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc,
              patch.object(self.arm, "jog_relative", wraps=self.arm.jog_relative) as relative,
              patch.object(self.arm, "_stage_targets", wraps=self.arm._stage_targets) as stage):
            try:
                def exchange(message):
                    proc.stdin.write(json.dumps(message) + "\n")
                    proc.stdin.flush()
                    return json.loads(proc.stdout.readline())

                msg = exchange(page)
                presses = ["plus", "minus", "stop"]
                targets = []
                actual = self.pose[27]
                for _ in range(90):
                    args = msg["args"]
                    action = args["action"]
                    reply = self.bundle.dispatch(CARD, args)
                    self.assertTrue(reply["success"], reply)
                    if action == "jog":
                        targets.append(reply["joints"]["right_elbow"]["target_deg"])
                    press = None
                    if reply["control_state"] == "IDLE" or reply.get("measured_arrival"):
                        press = presses[0]
                    msg = exchange({"result": reply, "press": press})
                    if msg.get("press"):
                        presses.pop(0)
                    if action == "stop":
                        break
                    for _ in range(6):
                        if self.frames:
                            actual = self.frames[-1].motor_cmd[27].q
                            if self.arm._final_written_at is not None:
                                actual -= math.radians(0.07)
                        self.tick(self.pose[:27] + (actual,) + self.pose[28:])
                    if msg.get("press") == "minus":
                        self.assertEqual(msg["actual"], f"{targets[0] - 0.07:.2f}°")
                self.assertEqual(presses, [])
                self.assertEqual(action, "stop")
                self.assertEqual(self.info()["control_state"], "STOPPING")
                self.assertEqual([c.args[1] for c in relative.call_args_list], [1, -1])
                self.assertEqual(stage.call_count, 3)  # hold plus two relative targets
                self.assertAlmostEqual(targets[0], math.degrees(self.pose[27]) + 1)
                self.assertAlmostEqual(targets[1], targets[0] - 0.07 - 1)
                self.assertEqual(self.arm._writes, len(self.frames))
                for frame in self.frames:
                    q = tuple(m.q for m in frame.motor_cmd)
                    self.assertEqual(q[:27] + q[28:], self.pose[:27] + self.pose[28:])
                self.writer_factory.assert_not_called()
            finally:
                proc.stdin.close()
                proc.wait(timeout=5)
