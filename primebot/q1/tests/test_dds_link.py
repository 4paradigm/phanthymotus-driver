"""End to end over real DDS against a fake Q1 on domain 93 (never the robot's domain 0).

Runs inside the driver image (needs the compiled aimdk_msgs):
    Q1_RUN_DDS_TESTS=1 python3 /work/primebot/q1/tests/test_dds_link.py
"""
import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
from io import BytesIO
from multiprocessing import Pipe
from pathlib import Path
from unittest.mock import patch
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@unittest.skipUnless(os.environ.get("Q1_RUN_DDS_TESTS") == "1", "requires the Q1 driver image")
class DdsLinkTest(unittest.TestCase):
    def test_imu_from_vendor_to_core(self):
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String

        from common.vendor_runtime import DriverBundle, DualDomainROS2
        from main import build_plugins
        from imu_source import FULL_IMU, TORSO_ORIENTATION

        ros = DualDomainROS2(93, 94)
        robot = Node("q1_imu_fixture", context=ros.ctx_robot)
        canvas = Node("q1_imu_canvas", context=ros.ctx_core)
        ros.executor_robot.add_node(robot)
        ros.executor_core.add_node(canvas)
        full_publisher = robot.create_publisher(Imu, FULL_IMU, qos_profile_sensor_data)
        torso_publisher = robot.create_publisher(Odometry, TORSO_ORIENTATION, qos_profile_sensor_data)
        frames = []
        canvas.create_subscription(String, "/test_q1/state/imu",
                                   lambda msg: frames.append(json.loads(msg.data)), 1)
        bundle = DriverBundle(build_plugins({"ros": {"robot_domain_id": 93}}, "test_q1", ros))

        full = Imu()
        full.header.frame_id = "imu_link"
        full.header.stamp.sec, full.header.stamp.nanosec = 123, 45
        full.orientation.w, full.orientation.z = math.sqrt(0.75), 0.5
        full.linear_acceleration.z = 9.81
        full.angular_velocity.z = 0.5
        torso = Odometry()
        torso.pose.pose.orientation.w = 1.0

        def wait(predicate, publish=lambda: None):
            end = time.monotonic() + 10
            while time.monotonic() < end:
                publish()
                if frames and predicate(frames[-1]):
                    return frames[-1]
                time.sleep(0.05)
            self.fail(f"Timed out waiting for IMU data; last frame: {frames[-1:]}")

        def publish_both():
            full_publisher.publish(full)
            torso_publisher.publish(torso)

        def call(action):
            return bundle.dispatch("imu", {"action": action})

        try:
            ros.start_spin()
            bundle.start_all()
            definition = next(tool for tool in bundle.get_all_tools() if tool["name"] == "imu")
            self.assertEqual(definition["type"], "sensor")
            self.assertEqual(definition["topic_out"], [{"topic": "/test_q1/state/imu", "format": "data/json"}])
            wait(lambda frame: frame["state"] == "waiting")

            reading = wait(lambda frame: frame["source_topic"] == FULL_IMU, publish_both)
            self.assertAlmostEqual(reading["quaternion"][0], math.sqrt(0.75))
            self.assertAlmostEqual(reading["quaternion"][3], 0.5)
            self.assertAlmostEqual(reading["rpy"][2], math.pi / 3)
            self.assertEqual(reading["gyroscope"], [0.0, 0.0, 0.5])
            self.assertEqual(reading["accelerometer"], [0.0, 0.0, 9.81])
            self.assertEqual(reading["frame_id"], "imu_link")
            self.assertEqual(reading["source_stamp_ns"], "123000000045")

            reading = wait(lambda frame: frame["source_topic"] == TORSO_ORIENTATION,
                           lambda: torso_publisher.publish(torso))
            self.assertEqual(reading["quaternion"], [1.0, 0.0, 0.0, 0.0])
            self.assertIsNone(reading["gyroscope"])
            self.assertIsNone(reading["accelerometer"])
            stale = wait(lambda frame: frame["state"] == "stale")
            self.assertIsNone(stale["quaternion"])

            self.assertEqual(call("stop")["state"], "idle")
            time.sleep(0.15)
            stopped = len(frames)
            end = time.monotonic() + 0.35
            while time.monotonic() < end:
                publish_both()
                time.sleep(0.05)
            self.assertEqual(len(frames), stopped)
            self.assertEqual(call("start")["state"], "running")
            wait(lambda frame: frame["source_topic"] == FULL_IMU, publish_both)
            self.assertEqual(call("info")["data"]["state"], "live")
        finally:
            bundle.stop_all()
            ros.shutdown()
            canvas.destroy_node()
            robot.destroy_node()

    def test_native_speech_uses_vendor_status(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from aimdk_msgs.msg import TtsStatus
        from aimdk_msgs.srv import PlayTts
        from tts import DOMAIN, TtsSession

        rclpy.init(domain_id=93)
        firmware = rclpy.create_node("q1_fake_tts")
        driver = rclpy.create_node("q1_tts_client")
        executor = SingleThreadedExecutor()
        executor.add_node(firmware)
        executor.add_node(driver)
        replies = []
        session = TtsSession(driver, replies.append)

        def play(request, response):
            response.tts_resp.is_success = True
            response.tts_resp.trace_id = request.tts_req.trace_id
            return response

        def wait(check):
            deadline = time.monotonic() + 4
            while not check():
                self.assertLess(time.monotonic(), deadline, "DDS callback timed out")
                executor.spin_once(timeout_sec=0.05)
                session.tick()

        firmware.create_service(PlayTts, "/aimdk_5Fmsgs/srv/PlayTts", play)
        status = firmware.create_publisher(TtsStatus, "/interaction/tts_status", qos_profile_sensor_data)
        try:
            wait(lambda: status.get_subscription_count() == 1)
            reader, writer = Pipe(duplex=False)
            with reader, writer:
                session.handle("request", ("speak", {"text": "test", "_trace": "test",
                               "_completion": writer}), time.monotonic() + 4)
                wait(lambda: bool(replies))
                self.assertTrue(replies[-1][2]["accepted"])
                result = TtsStatus(domain=DOMAIN, trace_id="test")
                result.tts_status.value = 4
                status.publish(result)
                wait(reader.poll)
                self.assertEqual(reader.recv()["state"], "completed")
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

    def test_screen_media_uses_shared_playemotion_and_fetchable_png(self):
        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from aimdk_msgs.msg import TtsStatus
        from aimdk_msgs.srv import PlayEmotion
        from rclpy.qos import qos_profile_sensor_data
        from tts import DOMAIN, BEGIN, PLAYING, END
        from PIL import Image
        from expression import ExpressionCard, SERVICE
        from screen_media import ScreenMediaCard
        from sdk_network import vendor_node, write_wired_profile

        # Force both the fixture and spawned worker onto loopback, even in a Q1 image.
        default_profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ):
            profile = Path(directory) / "loopback.xml"
            write_wired_profile(default_profile, "127.0.0.1", profile)
            os.environ.pop("Q1_ROBOT_IP", None)
            os.environ.pop("Q1_SCREEN_MODE", None)
            os.environ["Q1_FASTDDS_PROFILE"] = str(profile)
            os.environ["ROS_LOCALHOST_ONLY"] = "1"
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
            with vendor_node("q1_fake_screen", 93) as node:
                calls, fetched = [], []

                def play(request, response):
                    calls.append((request.type, list(request.emotion_ids), list(request.file_paths),
                                  request.priority, request.loop_count))
                    if request.type == "image" and request.file_paths[0].startswith("http://127.0.0.1:"):
                        with urlopen(request.file_paths[0], timeout=2) as image_response:
                            fetched.append(Image.open(BytesIO(image_response.read())).size)
                    response.header.header.code = 0
                    response.header.status.value = 1
                    return response

                node.create_service(PlayEmotion, SERVICE, play)
                publisher = node.create_publisher(TtsStatus, "/interaction/tts_status", qos_profile_sensor_data)

                def publish(trace, value):
                    msg = TtsStatus(domain=DOMAIN, trace_id="q1-tts-" + trace * 32)
                    msg.tts_status.value = value
                    publisher.publish(msg)

                def wait(predicate, message):
                    timeout = time.monotonic() + 12
                    while not predicate():
                        self.assertLess(time.monotonic(), timeout, message)
                        time.sleep(.05)

                stopping = threading.Event()

                def spin():
                    while not stopping.is_set():
                        rclpy.spin_once(node, timeout_sec=.05)

                spinner = threading.Thread(target=spin)
                os.environ["Q1_SCREEN_EFFECTS"] = "builtin"
                config = {"image_host": "127.0.0.1", "image_port": 0}
                media = ScreenMediaCard.from_config(93, config)
                screen = ExpressionCard(media.screen)

                def fire(hook):
                    spec = media.get_tool()["inputSchema"]["x-hooks"][hook]
                    return media.dispatch(spec["action"], dict(spec["params"]))

                spinner.start()
                try:
                    screen.start()
                    pid = screen.screen.worker.pid
                    media.start()
                    self.assertIsNotNone(pid)
                    self.assertEqual(media.screen.worker.pid, pid)
                    wait(lambda: screen.dispatch("info", {}).get("service_ready"), "expression discovery")
                    wait(lambda: media.dispatch("info", {}).get("service_ready"), "screen_media discovery")
                    wait(publisher.get_subscription_count, "native speech discovery")

                    # The bundle loads every plugin. That alone must never opt in.
                    screen.dispatch("start", {})
                    publish("a", BEGIN)
                    time.sleep(.4)
                    # Leave this utterance unterminated across the start boundary.
                    self.assertFalse(media.dispatch("info", {})["speech_effect"]["active"])
                    self.assertEqual(calls, [])
                    self.assertEqual(media.dispatch("start", {})["state"], "ready")
                    publish("a", PLAYING)
                    built_in = screen.dispatch("play", {"emotion": "happy"})
                    self.assertTrue(built_in["accepted"])
                    self.assertEqual(built_in["response_reason"], 0)
                    video = media.dispatch("play_video", {"path": "/fixture.mp4", "loop_count": 3})
                    self.assertTrue(video["accepted"])
                    self.assertEqual(video["request_id"], built_in["request_id"] + 1)
                    self.assertTrue(media.dispatch("draw", {"drawing": "[]"})["accepted"])
                    self.assertTrue(media.dispatch("reset", {})["accepted"])
                    self.assertEqual(calls[0], ("emotion", [3003], [], 0, 1))
                    self.assertEqual(calls[1], ("file", [], ["/fixture.mp4"], 0, 3))
                    self.assertEqual(calls[2][0], "image")
                    self.assertEqual(fetched, [(800, 480)])
                    self.assertEqual(calls[3], ("emotion", [3001], [], 0, 1))
                    status = media.dispatch("info", {})["last_request"]
                    self.assertEqual(status["action"], "reset")
                    self.assertIsNone(status["playback_completed"])

                    # The unchanged TTS card need not post any Core hooks.
                    publish("b", BEGIN)
                    # The service records calls before returning its response.
                    # Wait for the card to own the face so the idle check below
                    # exercises native speech, not the busy-screen queue.
                    wait(lambda: len(calls) >= 5 and not media.screen.lock.locked(),
                         "native speaking response pending")
                    effect = media.dispatch("info", {})["speech_effect"]
                    self.assertEqual(effect["showing"], "on_speaking")
                    self.assertTrue(effect["native_speech"])
                    self.assertEqual(len(calls), 5)
                    self.assertEqual(calls[-1], ("emotion", [3027], [], 0, 0))
                    publish("b", PLAYING)
                    self.assertEqual(media.dispatch("effect", {"hook_id": "on_idle"})["state"], "skipped")
                    publish("b", END)
                    release_deadline = time.monotonic() + 4
                    while True:
                        release = media.dispatch("info", {})
                        if (release.get("last_request", {}).get("action") == "on_idle"
                                and release["speech_effect"]["showing"] is None):
                            break
                        self.assertLess(time.monotonic(), release_deadline, "Speech face release timed out")
                        time.sleep(.05)
                    self.assertEqual(len(calls), 6)
                    self.assertEqual(calls[-1], ("emotion", [3001], [], 0, 1))

                    # Exercise the actual hook bindings through the same DDS client.
                    for hook, emotion, loops in (("on_kws_wakeup", 3020, 1), ("on_hearing", 3026, 1),
                                                 ("on_thinking", 3025, 0), ("on_error", 3005, 0)):
                        self.assertTrue(fire(hook)["accepted"])
                        self.assertEqual(calls[-1], ("emotion", [emotion], [], 0, loops))
                    self.assertEqual(fire("on_idle")["state"], "skipped")
                    wait(lambda: len(calls) == 11, "no handback after the error window")
                    self.assertEqual(calls[-1], ("emotion", [3001], [], 0, 1))
                    wait(lambda: not media.screen.lock.locked(), "screen response pending")
                    self.assertEqual(media.dispatch("stop", {})["state"], "idle")
                    self.assertEqual(fire("on_thinking")["state"], "skipped")
                    publish("c", BEGIN)
                    time.sleep(.4)
                    publish("c", END)
                    self.assertEqual(len(calls), 11, "a stopped screen_media must not respond to speech")

                    # Stub the codec and transfer so this fixture cannot contact a board.
                    legacy = ScreenMediaCard(media.screen, {"mode": "mp4"})
                    path = "/home/user/motus_screen/fixture.mp4"
                    try:
                        with patch("screen_media.encode_mp4", return_value=b"fixture"), \
                                patch.object(legacy.transfer, "publish", return_value=path):
                            reply = legacy.dispatch("draw", {"drawing": "[]", "duration_sec": 1})
                        self.assertTrue(reply["accepted"], reply)
                        self.assertEqual(calls[11:], [("file", [], [path], 0, 1)])
                        last = legacy.dispatch("info", {})["last_request"]
                        self.assertEqual((last["action"], last["request_id"]), ("draw", reply["request_id"]))
                    finally:
                        legacy.transfer.stop()
                finally:
                    media.stop()
                    screen.stop()
                    stopping.set()
                    spinner.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
