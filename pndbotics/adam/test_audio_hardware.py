"""Manual Jetson smoke test: python3 test_audio_hardware.py (requires the ReSpeaker)."""

import math
import struct
import threading
import time
from pathlib import Path


def main():
    import rclpy
    import yaml
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    from adam_audio import EOF, FORMAT, AudioChunk, AudioPlugin

    config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())["plugins"]["audio"]
    rclpy.init()
    executor = MultiThreadedExecutor()
    plugin = AudioPlugin(config, "adam_audio_smoke", executor)
    test = Node("adam_audio_smoke_test")
    executor.add_node(test)
    mic_frames = []
    test.create_subscription(AudioChunk, plugin.mic_topic, mic_frames.append, plugin.qos)
    tts = test.create_publisher(AudioChunk, "/adam_audio_smoke/tts", plugin.qos)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        assert plugin.dispatch("start", {"_tool_name": "mic"})["state"] == "running"
        args = {"_tool_name": "speaker", "input_topic": "/adam_audio_smoke/tts"}
        assert plugin.dispatch("start", args)["state"] == "running"
        deadline = time.monotonic() + 5
        while (len(mic_frames) < 10 or tts.get_subscription_count() != 1) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert len(mic_frames) >= 10, plugin.dispatch("info", {"_tool_name": "mic"})
        assert all(m.format == FORMAT and len(m.data) == 1024 for m in mic_frames[:10])
        print(f"Mic: {len(mic_frames)} live ROS AudioChunk frames", flush=True)

        for frame in range(20):
            msg = AudioChunk()
            msg.format = FORMAT
            msg.data = struct.pack("<512h", *(int(700 * math.sin(2 * math.pi * 440 * (frame * 512 + i) / 16000))
                                            for i in range(512)))
            tts.publish(msg)
            time.sleep(0.032)
        msg = AudioChunk()
        msg.format, msg.data = FORMAT, EOF
        tts.publish(msg)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            info = plugin.dispatch("info", args)
            if info["error"] or info["utterances_played"] == 1:
                break
            time.sleep(0.05)
        info = plugin.dispatch("info", args)
        assert info["frames_played"] == 20 and info["utterances_played"] == 1 and not info["error"], info
        print(f"Speaker: {info['frames_played']} ROS AudioChunk frames played via ALSA", flush=True)
    finally:
        plugin.stop()
        executor.shutdown()
        thread.join()
        plugin.close()
        test.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
