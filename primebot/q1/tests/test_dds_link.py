"""End to end over real DDS against a fake Q1 on domain 93 (never the robot's domain 0).

Runs inside the driver image (needs the compiled aimdk_msgs):
    Q1_RUN_DDS_TESTS=1 python3 /work/primebot/q1/tests/test_dds_link.py
"""
import os
import io
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@unittest.skipUnless(os.environ.get("Q1_RUN_DDS_TESTS") == "1", "requires the Q1 driver image")
class DdsLinkTest(unittest.TestCase):
    def test_motions_finish_on_robot_state_and_can_be_interrupted(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
        from aimdk_msgs.msg import McCommonState
        from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcPresetMotion, SetMcMotion
        from aimdk_msgs.srv import PlayTts, GetVolume, SetVolume, StopTtsTraceId
        from aimdk_msgs.msg import TtsStatus
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.task import Future
        from preset_postures import PLAYER_IDLE, PLAYER_PLAYING, PresetPosturesCard
        from preset_robot import MC_STATE, TORSO_ORIENTATION
        from vendor_link import VendorLink
        from tts import DOMAIN, NativeTtsCard

        rclpy.init(domain_id=93)
        node = rclpy.create_node("q1_fake_controller", start_parameter_services=False)
        robot = {"mode": 1002, "player": PLAYER_IDLE, "task": 0, "until": 0.0, "after": 1002}
        calls = []
        completions = []
        def callback(req, **kw):
            completions.append(json.loads(req.data))
            return io.BytesIO(b'{"ok":true}')
        mock_http = patch('acp.urllib.request.urlopen', side_effect=callback)
        mock_http.start()
        self.addCleanup(mock_http.stop)
        lock = threading.Lock()

        def query(req, response):
            response.header.code = 0
            response.info.current_action.value = robot["mode"]
            response.info.status.value = 100
            response.info.switch_ready = False  # the firmware RPC leaves this unset
            return response

        def command(kind):
            def callback(req, response):
                with lock:
                    robot["task"] += 1
                    if kind == "SetMcAction":
                        calls.append((kind, req.command.action.value))
                        robot["mode"] = req.command.action.value
                        robot["player"] = PLAYER_IDLE   # leaving a mimic mode ends the routine
                    elif kind == "SetMcPresetMotion":
                        calls.append((kind, req.motion.value, req.interrupt))
                        if req.interrupt:
                            robot["player"] = PLAYER_IDLE
                        else:
                            robot.update(player=PLAYER_PLAYING, until=time.monotonic() + 1, after=1005)
                    else:
                        calls.append((kind, req.motion))
                        robot.update(mode=1003, player=PLAYER_PLAYING,
                                     until=time.monotonic() + 30, after=1002)
                    response.response.header.code = 0
                    response.response.state.value = 1
                    response.response.task_id = robot["task"]
                return response
            return callback

        for typ in (GetMcAction, SetMcAction, SetMcPresetMotion, SetMcMotion):
            node.create_service(typ, "/aimdk_5Fmsgs/srv/" + typ.__name__,
                                query if typ is GetMcAction else command(typ.__name__))
        audio = {"volume": 30, "held": None}
        speech_calls, first_received = [], threading.Event()
        status_pub = node.create_publisher(TtsStatus, "/interaction/tts_status", qos_profile_sensor_data)
        def report(trace, code):
            msg = TtsStatus()
            msg.domain, msg.trace_id, msg.tts_status.value = DOMAIN, trace, code
            status_pub.publish(msg)

        async def speak(req, response):
            speech_calls.append((req.tts_req.text, req.tts_req.is_interrupted))
            if req.tts_req.text == "hold first response":
                audio["held"] = Future()
                audio["trace"] = req.tts_req.trace_id
                first_received.set()
                await audio["held"]
            elif req.tts_req.is_interrupted and audio["held"] is not None:
                report(audio["trace"], 4)
                audio["held"].set_result(None)
            else:
                audio["end"] = (req.tts_req.trace_id, time.monotonic() + .2)
            response.header.header.code = 0
            response.header.status.value = 0
            response.tts_resp.is_success = True
            response.tts_resp.trace_id = req.tts_req.trace_id
            return response

        def volume(req, response):
            if hasattr(req, "audio_volume"):
                audio["volume"] = req.audio_volume
            response.response.header.code = 0
            response.response.status.value = 1
            response.audio_volume = audio["volume"]
            return response

        node.create_service(PlayTts, "/aimdk_5Fmsgs/srv/PlayTts", speak,
                            callback_group=ReentrantCallbackGroup())
        for typ in (GetVolume, SetVolume):
            node.create_service(typ, "/aimdk_5Fmsgs/srv/" + typ.__name__, volume)
        def stop_speech(req, response):
            report(req.trace_id, 4)
            response.header.header.code = 0
            return response
        node.create_service(StopTtsTraceId, "/aimdk_5Fmsgs/srv/StopTtsTraceId", stop_speech)
        torso = node.create_publisher(Odometry, TORSO_ORIENTATION, qos_profile_sensor_data)
        state_pub = node.create_publisher(McCommonState, MC_STATE, qos_profile_sensor_data)
        upright = Odometry()
        upright.pose.pose.orientation.w = 1.

        def publish():
            if "end" in audio and time.monotonic() >= audio["end"][1]:
                report(audio.pop("end")[0], 3)
            with lock:
                if robot["player"] == PLAYER_PLAYING and time.monotonic() > robot["until"]:
                    robot.update(player=PLAYER_IDLE, mode=robot["after"])
                state = McCommonState()
                state.action_info.current_action.value = robot["mode"]
                state.action_info.status.value = 100
                state.action_info.switch_ready = True
                state.motion_status.player_state.value = robot["player"]
                state.is_moving = robot["player"] != PLAYER_IDLE
                state.task_info.task_id = robot["task"]
            state_pub.publish(state)
            torso.publish(upright)

        node.create_timer(.05, publish)
        stopping = threading.Event()
        spinner = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=.05)
                                                  for _ in iter(stopping.is_set, True)])
        spinner.start()

        link = VendorLink(93)
        card = PresetPosturesCard(link)
        tts = NativeTtsCard(link)
        first_thread = None
        notified = []
        card._notify = lambda action_id, status, result, tool, **kw: notified.append((action_id, status, result))

        def wait(condition, timeout):
            end = time.monotonic() + timeout
            while not condition():
                self.assertLess(time.monotonic(), end)
                time.sleep(.05)

        def run(action):
            result = card.dispatch(action, {"confirm": True})
            self.assertEqual(result["state"], "accepted", result)
            card.response_sent(result["action_id"])
            return str(result["action_id"])

        try:
            card.start()
            wait(lambda: link.state() == "ready", 40)
            self.assertEqual(card.dispatch("status", {})["state"], "ready")

            # A gesture: accepted first, completed only after the player went back to IDLE.
            wave = run("wave")
            self.assertEqual(notified, [])
            wait(lambda: notified, 10)
            self.assertEqual(notified[-1][:2], (wave, "completed"))
            self.assertTrue(notified[-1][2]["execution_confirmed"])

            # A whole-body routine interrupted halfway reports cancelled, not completed.
            notified.clear()
            boxing = run("boxing")
            wait(lambda: robot["player"] == PLAYER_PLAYING, 5)
            self.assertEqual(tts.dispatch("get_volume", {})["volume"], 30)
            self.assertEqual(tts.dispatch("set_volume", {"volume": 40})["volume"], 40)
            self.assertEqual(tts.dispatch("get_volume", {})["volume"], 40)
            first_result = []
            first_thread = threading.Thread(target=lambda: first_result.append(
                tts.dispatch("speak", {"text": "hold first response"})))
            first_thread.start()
            self.assertTrue(first_received.wait(5))
            self.assertTrue(first_thread.is_alive())
            replacement = tts.dispatch("speak", {"text": "replacement", "interrupt": True})
            self.assertEqual(replacement["ret"], 0)
            first_thread.join(3)
            self.assertFalse(first_thread.is_alive())
            self.assertEqual(first_result[0]["ret"], 0)
            tts.response_sent(first_result[0]["action_id"])
            tts.response_sent(replacement["action_id"])
            wait(lambda: any(e["action_id"] == str(first_result[0]["action_id"]) for e in completions), 5)
            self.assertEqual(completions[-1]["status"], "cancelled")
            self.assertEqual(tts.dispatch("interrupt", {})["ret"], 0)
            wait(lambda: len(completions) == 2, 5)
            natural = tts.dispatch("speak", {"text": "natural end"})
            tts.response_sent(natural["action_id"])
            wait(lambda: len(completions) == 3, 5)
            self.assertEqual(completions[-1]["status"], "completed")
            self.assertTrue(completions[-1]["result"]["execution_confirmed"])
            self.assertEqual(speech_calls[:2], [("hold first response", False), ("replacement", True)])
            tts.stop()  # Local TTS lifecycle never stops the tracked factory motion.
            self.assertEqual(robot["player"], PLAYER_PLAYING)
            time.sleep(.5)
            self.assertEqual(card.dispatch("cheer", {"confirm": True})["state"], "busy")
            self.assertEqual(card.dispatch("stop_motion", {})["state"], "accepted")
            wait(lambda: notified, 10)
            self.assertEqual(notified[-1][:2], (boxing, "cancelled"))

            # A basic posture completes when the controller settles in the target mode.
            notified.clear()
            lie = run("lie_face_up")
            wait(lambda: notified, 10)
            self.assertEqual(notified[-1][:2], (lie, "completed"))
            self.assertEqual(calls, [("SetMcAction", 1005), ("SetMcPresetMotion", 3004, False),
                                     ("SetMcAction", 1002), ("SetMcMotion", "BOXING"),
                                     ("SetMcAction", 1002), ("SetMcAction", 1010)])
        finally:
            tts.stop()
            card.close()
            if first_thread is not None:
                first_thread.join(2)
            stopping.set()
            spinner.join(timeout=3)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
