"""Exercise the built Q1 driver's MCP, audio stream and volume services on loopback."""

import json
import os
import queue
import socketserver
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from urllib.error import URLError
from urllib.request import Request, urlopen

from aimdk_msgs.msg import CommonState
from aimdk_msgs.srv import GetVolume, SetVolume
from audio_msgs.msg import AudioChunk
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from common.vendor_runtime import DualDomainROS2


MOTUS_AUDIO_EOF = b"\x01\x00\xff\xff\x01\x00\xff\xff"


class SpeakerTest(unittest.TestCase):
    def test_mcp_to_robot_audio(self):
        streams = queue.Queue()
        volume = 26

        class Sink(socketserver.StreamRequestHandler):
            def handle(self):
                streams.put(self.rfile.read())

        def respond(request, response):
            nonlocal volume
            if isinstance(request, SetVolume.Request):
                volume = request.audio_volume
            response.response.status.value = CommonState.SUCCESS
            response.audio_volume = volume
            return response

        def rpc(method, **params):
            request = Request("http://127.0.0.1:15748/mcp", headers={"Content-Type": "application/json"},
                              data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": method,
                                               "params": params}).encode())
            with urlopen(request, timeout=20) as response:
                payload = json.load(response)
            self.assertNotIn("error", payload)
            return payload["result"]

        def call(action, **args):
            return json.loads(rpc("tools/call", name="speaker",
                                  arguments={"action": action, **args})["content"][0]["text"])

        with socketserver.TCPServer(("127.0.0.1", 0), Sink) as sink, tempfile.TemporaryDirectory() as folder:
            sink.timeout = 5
            ros = DualDomainROS2(87, 88)
            vendor = Node("mock_q1_volume", context=ros.ctx_robot, start_parameter_services=False)
            canvas = Node("mock_motus_audio", context=ros.ctx_core, start_parameter_services=False)
            ros.executor_robot.add_node(vendor)
            ros.executor_core.add_node(canvas)
            for service in (GetVolume, SetVolume):
                vendor.create_service(service, f"/aimdk_5Fmsgs/srv/{service.__name__}", respond)
            topic = "/test_q1/audio"
            audio = canvas.create_publisher(AudioChunk, topic, qos_profile_sensor_data)
            ros.start_spin()

            config = Path(folder) / "config.json"
            config.write_text(json.dumps({"mcp_port": 15748, "ros_namespace": "test_q1",
                                          "ros": {"robot_domain_id": 87, "core_domain_id": 88},
                                          "speaker": {"port": sink.server_address[1], "timeout_s": 3}}),
                              encoding="utf-8")
            profile = Path(folder) / "fastdds.xml"
            profile.write_text(
                '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
                '<participant profile_name="q1_test"><rtps><name>q1_test</name></rtps></participant>'
                '</profiles>', encoding="utf-8")
            main = Path(__file__).resolve().parents[1] / "main.py"
            env = dict(os.environ, CONFIG_PATH=str(config), Q1_SPEAKER_HOST="127.0.0.1",
                       Q1_FASTDDS_PROFILE=str(profile))
            env.pop("Q1_PULSE_PLAYBACK_SINK", None)
            driver = subprocess.Popen([sys.executable, str(main)], env=env)
            try:
                deadline = time.monotonic() + 12
                while True:
                    try:
                        tools = {tool["name"]: tool for tool in rpc("tools/list")["tools"]}
                        break
                    except URLError:
                        if driver.poll() is not None or time.monotonic() >= deadline:
                            raise
                        time.sleep(0.1)

                self.assertEqual(tools["battery"]["type"], "sensor")
                self.assertEqual(tools["speaker"]["type"], "actuator")
                self.assertEqual(tools["speaker"]["topic_in"][0]["format"], "audio/pcm-16k")
                self.assertEqual(call("get_volume"), {"ret": 0, "volume": 26})
                self.assertEqual(call("set_volume", volume=0), {"ret": 0, "volume": 0})
                self.assertEqual(call("set_volume", volume=101)["state"], "error")
                self.assertEqual(call("get_volume")["volume"], 0)
                self.assertEqual(call("start", input_topic="/bad topic")["state"], "error")
                self.assertEqual(call("start", input_topic=topic)["state"], "ready")
                deadline = time.monotonic() + 6
                while not audio.get_subscription_count() and time.monotonic() < deadline:
                    time.sleep(0.05)
                self.assertTrue(audio.get_subscription_count(), "driver did not subscribe to AudioChunk")

                receiver = threading.Thread(target=sink.handle_request)
                receiver.start()
                try:
                    pcm_chunks = (struct.pack("<2h", 0, 300), struct.pack("<2h", 600, -300),
                                  struct.pack("<2h", 900, 0))
                    for data in pcm_chunks:
                        audio.publish(AudioChunk(format="audio/pcm-16k", data=data))
                        time.sleep(0.05)
                    audio.publish(AudioChunk(format="audio/pcm-16k", data=MOTUS_AUDIO_EOF))
                    self.assertEqual(struct.unpack("<18h", streams.get(timeout=5)),
                                     (0, 0, 0, 100, 200, 300, 400, 500, 600, 300, 0, -300,
                                      100, 500, 900, 600, 300, 0))
                    info = call("info")
                    self.assertEqual(info["state"], "running")
                    self.assertEqual((info["input_samples"], info["output_samples"]), (6, 18))
                    self.assertEqual(info["error"], "")
                finally:
                    self.assertEqual(call("stop")["state"], "idle")
                    receiver.join(timeout=6)
            finally:
                driver.terminate()
                try:
                    driver.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    driver.kill()
                    driver.wait()
                ros.executor_robot.remove_node(vendor)
                ros.executor_core.remove_node(canvas)
                ros.shutdown()
                for worker in ros._threads:
                    worker.join(timeout=3)
                    self.assertFalse(worker.is_alive(), "ROS executor did not shut down")
                vendor.destroy_node()
                canvas.destroy_node()


if __name__ == "__main__":
    unittest.main()
