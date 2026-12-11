"""End to end over real DDS against a fake Q1 on domain 93 (never the robot's domain 0).

Runs inside the driver image (needs the compiled aimdk_msgs):
    Q1_RUN_DDS_TESTS=1 python3 /work/primebot/q1/tests/test_dds_link.py
"""
import json
import os
import sys
import threading
import time
import unittest
from multiprocessing import Pipe
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@unittest.skipUnless(os.environ.get("Q1_RUN_DDS_TESTS") == "1", "requires the Q1 driver image")
class DdsLinkTest(unittest.TestCase):
    def test_native_speech_requires_authoritative_outcomes(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from aimdk_msgs.msg import TtsStatus
        from aimdk_msgs.srv import PlayTts
        from std_msgs.msg import String
        from tts import COMPLETION_TOPIC, DOMAIN, TtsSession

        rclpy.init(domain_id=93)
        firmware = rclpy.create_node("q1_fake_tts")
        driver = rclpy.create_node("q1_tts_client")
        executor = SingleThreadedExecutor()
        executor.add_node(firmware)
        executor.add_node(driver)
        calls, replies, raw_states = [], [], []

        class ObservedTtsSession(TtsSession):
            def observe(self, msg):
                super().observe(msg)
                raw_states.append(msg.trace_id)

        session = ObservedTtsSession(driver, replies.append)

        def play(request, response):
            calls.append(request.tts_req.trace_id)
            response.tts_resp.is_success = True
            response.tts_resp.trace_id = request.tts_req.trace_id
            return response

        def wait(check):
            deadline = time.monotonic() + 4
            while not check():
                self.assertLess(time.monotonic(), deadline, "DDS callback timed out")
                executor.spin_once(timeout_sec=0.05)

        firmware.create_service(PlayTts, "/aimdk_5Fmsgs/srv/PlayTts", play)
        status = firmware.create_publisher(TtsStatus, "/interaction/tts_status", qos_profile_sensor_data)
        try:
            self.assertTrue(session.clients["speak"].wait_for_service(timeout_sec=4))
            session.handle("offline", ("speak", {"text": "test"}), time.monotonic() + 0.1)
            session.tick()
            self.assertIsNone(session.pending["offline"]["future"])
            time.sleep(0.12)
            session.tick()
            self.assertEqual(replies[-1][2]["error"], "completion_unavailable")
            self.assertEqual(calls, [])

            outcomes = firmware.create_publisher(String, COMPLETION_TOPIC, 1)
            wait(lambda: outcomes.get_subscription_count() == status.get_subscription_count() == 1)
            for state in ("completed", "stopped"):
                trace = f"test-{state}"
                reader, writer = Pipe(duplex=False)
                with reader, writer:
                    outcomes.publish(String(data="{}"))
                    wait(lambda: session.outcomes_ready(time.monotonic()))
                    session.handle(trace, ("speak", {"text": "test", "_trace": trace,
                                                   "_completion": writer}), time.monotonic() + 4)

                    def answered():
                        session.tick()
                        return trace not in session.pending

                    wait(answered)
                    self.assertTrue(replies[-1][2]["accepted"])
                    raw = TtsStatus(domain=DOMAIN, trace_id=trace)
                    raw.tts_status.value = 4  # v1.2.1.18 uses STOP for either outcome
                    status.publish(raw)
                    wait(lambda: trace in raw_states)
                    self.assertFalse(reader.poll())
                    outcomes.publish(String(data=json.dumps({trace: state})))
                    wait(reader.poll)
                    self.assertEqual(reader.recv()["state"], state)
        finally:
            session.close()
            executor.shutdown()
            driver.destroy_node()
            firmware.destroy_node()
            rclpy.shutdown()

    def test_motions_finish_on_robot_state_and_can_be_interrupted(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
        from aimdk_msgs.msg import McCommonState
        from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcPresetMotion, SetMcMotion
        from preset_postures import PLAYER_IDLE, PLAYER_PLAYING, PresetPosturesCard
        from preset_robot import MC_STATE, TORSO_ORIENTATION
        from vendor_link import VendorLink

        rclpy.init(domain_id=93)
        node = rclpy.create_node("q1_fake_controller", start_parameter_services=False)
        robot = {"mode": 1002, "player": PLAYER_IDLE, "task": 0, "until": 0.0, "after": 1002}
        calls = []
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
        torso = node.create_publisher(Odometry, TORSO_ORIENTATION, qos_profile_sensor_data)
        state_pub = node.create_publisher(McCommonState, MC_STATE, qos_profile_sensor_data)
        upright = Odometry()
        upright.pose.pose.orientation.w = 1.

        def publish():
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
            card.close()
            stopping.set()
            spinner.join(timeout=3)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
