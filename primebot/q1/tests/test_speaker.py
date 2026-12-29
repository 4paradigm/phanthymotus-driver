"""Exercise the Q1 speaker stream, Pulse writer, endpoint routing and DDS integration."""

import ctypes
import json
import multiprocessing
import os
import queue
import socket
import socketserver
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch
from urllib.error import URLError
from urllib.request import Request, urlopen

from primebot.q1.tests.dds_test_domains import reserve_dds_domains
from common.vendor_runtime import DualDomainROS2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pulse_playback import PulsePlayback
from speaker import (BLOCK_BYTES, FILE_MAX_BLOCKS, INPUT_BYTES_PER_SECOND, LIVE_BLOCK_S, LIVE_MAX_BLOCKS,
                     LIVE_PULSE_PREROLL_S, LiveQueue, Resample, SpeakerCard, Stream)

try:
    from aimdk_msgs.msg import CommonState
    from aimdk_msgs.srv import GetVolume, SetVolume
    from audio_msgs.msg import AudioChunk
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    HAS_Q1_ROS = True
except ImportError:
    HAS_Q1_ROS = False


MOTUS_AUDIO_EOF = b"\x01\x00\xff\xff\x01\x00\xff\xff"


def _make_chunk(pcm, stamp_sec=0):
    if HAS_Q1_ROS:
        msg = AudioChunk(format="audio/pcm-16k", data=pcm)
        msg.header.stamp.sec = stamp_sec
        return msg
    return SimpleNamespace(
        format="audio/pcm-16k",
        data=pcm,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp_sec, nanosec=0)),
    )


class SpeakerTest(unittest.TestCase):
    def test_interleaved_streams_preserve_only_their_own_sample_history(self):
        first, second = Resample(), Resample()
        self.assertEqual(first.convert(struct.pack("<h", 300)), struct.pack("<3h", 300, 300, 300))
        self.assertEqual(second.convert(struct.pack("<h", -300)), struct.pack("<3h", -300, -300, -300))
        self.assertEqual(first.convert(bytes(2)), struct.pack("<3h", 200, 100, 0))
        self.assertEqual(second.convert(bytes(2)), struct.pack("<3h", -200, -100, 0))

    def test_only_shorten_a_pause_when_queued_audio_covers_the_next_packet(self):
        frames = LiveQueue()
        quiet = struct.pack("<h", 9) * 512
        speech = struct.pack("<h", -400) * 512
        frames.put((quiet, 0))
        frames.put((speech, 0))
        self.assertFalse(frames.skip_pause(quiet, 1, 1))  # Keep the two-block reserve.
        frames.put((speech, 0))
        frames.burst_end = 1.256
        self.assertFalse(frames.skip_pause(quiet, 1, 1.14))
        self.assertFalse(frames.skip_pause(quiet, 1.14, 1.14, buffered=True))
        self.assertTrue(frames.skip_pause(quiet, 1.15, 1.15, buffered=True))
        self.assertFalse(frames.skip_pause(speech, 1, 1.2))
        self.assertFalse(frames.skip_pause(quiet[:100], 1, 1.2))
        self.assertEqual((frames.skipped_quiet, frames.trimmed), (512, 0))

    def test_backlog_trims_late_silence_without_waiting_a_second_or_crossing_eof(self):
        frames = LiveQueue()
        quiet = bytes(1024)
        for _ in range(4):
            frames.put((quiet, 0))
        frames.put((None, 0))
        frames.put((struct.pack("<h", 1000) * 512, 0))
        self.assertFalse(frames.skip_pause(quiet, 1, 1.03))
        self.assertTrue(frames.skip_pause(quiet, 1, 1.09))
        frames.get_nowait()
        self.assertFalse(frames.skip_pause(quiet, 1, 1.09))
        self.assertEqual((frames.skipped_quiet, frames.trimmed), (0, 512))

    def test_live_queue_evicts_audio_when_eof_markers_fill_the_overlap(self):
        frames = LiveQueue()
        for _ in range(4):
            frames.put((None, 0))
        for _ in range(frames.maxsize - 4):
            frames.put((bytes(1024), 0))
        self.assertEqual(frames.make_room(), 512)
        self.assertEqual(frames.qsize(), frames.maxsize - 1)

    def test_completion_cleanup_failure_still_notifies_core(self):
        import acp

        receiver = MagicMock()
        receiver.__enter__.return_value = receiver
        receiver.__exit__.return_value = False
        receiver.recv.return_value = {"state": "completed", "busy": False}

        def fail_cleanup(_):
            raise RuntimeError("cleanup failed")

        with patch("acp.acp_notify") as notify:
            acp._report_completion(receiver, "action", "speaker", "start", fail_cleanup)
        notify.assert_called_once()
        self.assertEqual(notify.call_args.args[1], "completed")

    def test_late_burst_does_not_move_the_next_packet_deadline(self):
        with patch("speaker.Thread"), patch("speaker.time") as clock:
            stream = Stream(Mock(), live=True)
            clock.monotonic.return_value = 10.0
            stream.offer(_make_chunk(bytes(8192)))
            for _ in range(8):
                stream.blocks.get_nowait()
            # Next browser packet catches up 53 ms later. Its DDS chunks still
            # play in order, independently of the prior 256 ms burst.
            clock.monotonic.return_value = 10.053
            for _ in range(3):
                stream.offer(_make_chunk(bytes(1024)))
            for i in range(3):
                _, due = stream.blocks.get_nowait()
                self.assertAlmostEqual(due, 10.053 + i * LIVE_BLOCK_S)

    def test_overflow_protects_louder_frames_and_releases_the_reserve_after_recovery(self):
        with patch("speaker.Thread"):
            stream = Stream(Mock(), live=True)
            q = stream.blocks

            def push(value):
                stream.offer(_make_chunk(struct.pack("<h", value) * 512))

            # The quietest block of the new packet must survive overflow.
            for value in [900, -20, 1000, 1000, 0] + [1000] * (q.maxsize - 5):
                push(value)
            push(1100)
            self.assertEqual(stream.dropped, 512)
            self.assertEqual(q.get_nowait()[0], struct.pack("<h", 900) * 512)
            self.assertEqual(q.get_nowait()[0], struct.pack("<h", 1000) * 512)
            self.assertEqual(q.get_nowait()[0], struct.pack("<h", 1000) * 512)
            self.assertEqual(q.get_nowait()[0], bytes(1024))
            # Don't refill the extra slots as soon as the writer frees them.
            depth = q.qsize()
            push(1200)
            self.assertEqual(q.qsize(), depth)
            while q.qsize() > 2:
                q.get_nowait()
            for _ in range(q.maxsize - 2):
                push(1300)
            self.assertTrue(q.full())
            self.assertEqual(stream.dropped, 1024)

    def test_live_pulse_builds_one_reserve_and_still_rejects_stale_input(self):
        output = Mock(target_buffer_ms=48)
        played = threading.Event()
        samples = []

        def sendall(pcm):
            samples.append(struct.unpack("<h", pcm[-2:])[0])
            if len(samples) == 2:
                played.set()
            return len(pcm)

        output.sendall.side_effect = sendall
        with patch("speaker.time") as clock:
            clock.monotonic.return_value = 10.0
            clock.time_ns.return_value = 1_100_000_000
            stream = Stream(lambda: output, live=True, open_immediately=True)

            def advance(seconds):
                clock.monotonic.return_value += seconds
                return False

            try:
                with patch.object(stream.stopping, "wait", side_effect=advance) as wait:
                    stream.offer(_make_chunk(struct.pack("<h", 5) * 512, stamp_sec=1))
                    stream.offer(_make_chunk(struct.pack("<h", 10) * 512))
                    stream.offer(_make_chunk(struct.pack("<h", 20) * 512))
                    self.assertTrue(played.wait(2))
                    self.assertAlmostEqual(wait.call_args_list[0].args[0], LIVE_BLOCK_S)
                    self.assertAlmostEqual(sum(call.args[0] for call in wait.call_args_list), LIVE_PULSE_PREROLL_S)
            finally:
                stream.close()
        self.assertEqual(samples, [10, 20])
        self.assertEqual(stream.dropped, 512)

    def test_live_stream_drops_old_audio_and_counts_unwritten_samples(self):
        first_write = threading.Event()
        resume_output = threading.Event()
        last_write = threading.Event()
        writes = []

        def sendall(pcm):
            value = struct.unpack("<6h", pcm)[-1]
            writes.append(value)
            if value == 10:
                first_write.set()
                resume_output.wait(5)
                return 0  # The output accepted nothing before its deadline.
            if value == 40:
                return 6  # One of two input samples reached the output.
            if value == 60:
                last_write.set()
            return len(pcm)

        output = Mock(target_buffer_ms=48)
        output.sendall.side_effect = sendall
        open_output = Mock(return_value=output)
        with patch("speaker.time") as clock, patch("speaker.LIVE_MAX_BLOCKS", 3):
            clock.monotonic.return_value = 10.0
            clock.time_ns.return_value = 2_000_000_000
            stream = Stream(open_output, live=True, open_immediately=True)

            def offer(value, stamp_sec=0):
                stream.offer(_make_chunk(struct.pack("<2h", value, value), stamp_sec=stamp_sec))

            try:
                offer(10)
                self.assertTrue(first_write.wait(5))
                offer(20)  # Evicted when the three-block queue fills.
                offer(30, stamp_sec=1)  # One second old, so never queued.
                offer(40)
                offer(50)
                offer(60)  # Evicts 20 from the bounded queue.
                resume_output.set()
                self.assertTrue(last_write.wait(5))
            finally:
                resume_output.set()
                stream.close()

        self.assertEqual(writes, [10, 40, 50, 60])
        self.assertEqual((stream.received, stream.dropped, stream.sent), (12, 7, 15))
        self.assertEqual(stream.output_write_timeouts, 2)
        self.assertEqual(stream.error, "")
        open_output.assert_called_once_with()
        output.close.assert_called_once_with()

    def test_live_browser_burst_preserves_all_eight_frames_in_order(self):
        frames = [struct.pack("<h", index) * 512 for index in range(1, 9)]
        for packets in ([b"".join(frames)], frames):
            with self.subTest(packet_count=len(packets)):
                resume = threading.Event()
                complete = threading.Event()
                writes = []
                with patch("speaker.time") as clock:
                    clock.monotonic.return_value = 10.0

                    def advance(seconds):
                        resume.wait(2)  # Enqueue the entire burst before the first scheduling decision.
                        clock.monotonic.return_value += seconds
                        return False

                    def sendall(pcm):
                        writes.append(struct.unpack("<h", pcm[-2:])[0])
                        clock.monotonic.return_value += 0.032
                        if len(writes) == 8:
                            complete.set()
                        return len(pcm)

                    output = Mock(sendall=sendall, target_buffer_ms=48)
                    stream = Stream(lambda: output, live=True, open_immediately=True)
                    try:
                        with patch.object(stream.stopping, "wait", side_effect=advance) as wait:
                            for packet in packets:
                                stream.offer(_make_chunk(packet))
                            resume.set()
                            self.assertTrue(complete.wait(2))
                            self.assertAlmostEqual(sum(c.args[0] for c in wait.call_args_list), LIVE_BLOCK_S)
                    finally:
                        resume.set()
                        stream.close()
                self.assertEqual(writes, list(range(1, 9)))
                self.assertEqual((stream.received, stream.dropped, stream.sent), (4096, 0, 12288))

    def test_unterminated_clip_drains_after_silence_but_preconnect_stays_open(self):
        closed = threading.Event()
        output = Mock()
        output.sendall.return_value = None
        output.close.side_effect = closed.set
        stream = Stream(lambda: output, connect_tcp=True)
        self.addCleanup(stream.close)
        self.assertFalse(closed.wait(0.95))
        stream.offer(_make_chunk(bytes(640)))
        self.assertTrue(closed.wait(2))
        output.drain.assert_called_once()

    def test_rejects_unbounded_input_before_copy(self):
        with patch("speaker.Thread"):
            stream = Stream(Mock())
        stream.offer(_make_chunk(bytes(256 * 1024 + 2)))
        self.assertEqual((stream.invalid, stream.dropped), (1, 131073))
        self.assertTrue(stream.blocks.empty())

    def test_full_file_queue_keeps_eof_before_the_next_clip(self):
        with patch("speaker.Thread"):
            stream = Stream(Mock())
        for _ in range(4):
            stream.offer(_make_chunk(bytes(32000)))
        stream.offer(_make_chunk(bytes(640)))  # Audio may overflow, the EOF must still fit.
        stream.offer(_make_chunk(MOTUS_AUDIO_EOF))
        self.assertEqual(stream.dropped, 320)
        for _ in range(200):
            self.assertIsNotNone(stream.blocks.get_nowait()[0])
        stream.offer(_make_chunk(bytes(640)))
        self.assertIsNone(stream.blocks.get_nowait()[0])
        self.assertEqual(stream.blocks.get_nowait()[0], bytes(640))

    def test_oversized_audio_chunk_is_split_instead_of_discarded(self):
        with patch("speaker.Thread"):
            stream = Stream(Mock())
        stream.offer(_make_chunk(bytes(INPUT_BYTES_PER_SECOND + 640)))
        self.assertEqual(stream.invalid, 0)
        self.assertEqual(stream.received, (INPUT_BYTES_PER_SECOND + 640) // 2)
        blocks = []
        while True:
            try:
                block, _ = stream.blocks.get_nowait()
            except queue.Empty:
                break
            blocks.append(block)
        self.assertEqual([len(block) for block in blocks], [BLOCK_BYTES] * 51)

    def test_live_stream_ignores_mismatched_clock_domain_stamps(self):
        played = threading.Event()
        writes = []
        output = Mock(target_buffer_ms=48)

        def sendall(pcm):
            writes.append(struct.unpack("<6h", pcm)[-1])
            played.set()
            return len(pcm)

        output.sendall.side_effect = sendall
        with patch("speaker.time") as clock:
            clock.monotonic.return_value = 10.0
            # Simulate CLOCK_REALTIME in 2026 against a monotonic/sim_time stamp of 120s.
            clock.time_ns.return_value = 1_796_000_000_000_000_000
            stream = Stream(lambda: output, live=True, open_immediately=True)
            try:
                stream.offer(_make_chunk(struct.pack("<2h", 77, 77), stamp_sec=120))
                self.assertTrue(played.wait(2))
            finally:
                stream.close()

        self.assertEqual(writes, [77])
        self.assertEqual((stream.received, stream.dropped, stream.sent), (2, 0, 6))

    def test_start_infers_live_policy_from_the_input_topic(self):
        qos, node = Mock(), Mock()
        modules = {"audio_msgs.msg": Mock(), "rclpy.node": node, "rclpy.qos": qos,
                   "rclpy.exceptions": Mock(), "rclpy.validate_full_topic_name": Mock()}
        with patch.dict(sys.modules, modules), patch("speaker.Thread"), patch.dict(os.environ, {}, clear=True), \
                patch.object(SpeakerCard, "_open_output", return_value=Mock(target_buffer_ms=None)):
            card = SpeakerCard(Mock(), Mock(), {})
            self.addCleanup(card.stop)
            schema = card.get_tool()["inputSchema"]
            self.assertEqual(schema["x-action-params"]["start"]["params"], ["input_topic"])
            self.assertNotIn("live", schema["properties"])
            self.assertFalse(card.dispatch("start", {"input_topic": "/another/audio", "live": True})["live"])
            qos.QoSProfile.assert_called_with(depth=FILE_MAX_BLOCKS + 1, reliability=qos.ReliabilityPolicy.BEST_EFFORT)
            self.assertTrue(card.dispatch("start", {"input_topic": "/remote_control/mic", "live": False})["live"])
            qos.QoSProfile.assert_called_with(depth=LIVE_MAX_BLOCKS, reliability=qos.ReliabilityPolicy.BEST_EFFORT)
            self.assertIsInstance(card.stream.blocks, LiveQueue)
            stream = card.stream
            card.dispatch("start", {"input_topic": "/remote_control/mic"})
            self.assertIs(card.stream, stream)
            self.assertEqual(node.Node.call_count, 2)
            self.assertIs(node.Node.return_value.create_subscription.call_args.args[3], qos.QoSProfile.return_value)
            self.assertFalse(card.dispatch("start", {"input_topic": "/remote_control/audio"})["live"])

    def test_live_topics_follow_onboard_mic_and_deployment_without_canvas_settings(self):
        modules = {name: Mock() for name in ("audio_msgs.msg", "rclpy.node", "rclpy.qos",
                                            "rclpy.exceptions", "rclpy.validate_full_topic_name")}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {}, clear=True), \
                patch.object(SpeakerCard, "_open_output", return_value=Mock(target_buffer_ms=None)):
            for topics in (["/relay/mic"], "/relay/mic", []):
                with self.subTest(topics=topics):
                    card = SpeakerCard(Mock(), Mock(), {"live_topics": topics}, mic_topic="/other/mic/audio")
                    try:
                        for topic, live in (("/other/mic/audio", True), ("/relay/mic", bool(topics)),
                                            ("/relay", False), ("/remote_control/mic", False)):
                            self.assertEqual(card.dispatch("start", {"input_topic": topic})["live"], live)
                    finally:
                        card.stop()

    def test_speaker_has_no_instance_config_or_interrupt_action(self):
        card = SpeakerCard(Mock(), Mock(), {})
        definition = card.get_tool()
        self.assertNotIn("configSchema", definition)
        self.assertNotIn("x-hooks", definition["inputSchema"])
        actions = set(definition["inputSchema"]["properties"]["action"]["enum"])
        self.assertNotIn("config", actions)
        self.assertNotIn("interrupt", actions)
        self.assertEqual(actions, {"start", "stop", "info", "get_volume", "set_volume"})
        self.assertEqual(set(definition["inputSchema"]["x-action-params"]), actions)
        self.assertTrue(json.dumps(definition, ensure_ascii=False).isascii())
        self.assertIsNone(card.dispatch("interrupt", {}))
        self.assertIsNone(card.dispatch("config", {"live": True}))

    def test_pulse_playback_and_volume_use_the_same_server(self):
        config = {"pulse_sink": "board", "pulse_server": "tcp:board"}
        for env, server, sink in (
            ({"Q1_SPEAKER_PULSE_SERVER": "unix:/override", "Q1_PULSE_PLAYBACK_SINK": "out"},
             "unix:/override", "out"),
            ({"PULSE_SERVER": "unix:/default"}, "tcp:board", "board"),
            ({}, "tcp:board", "board"),
        ):
            with self.subTest(env=env), patch.dict(os.environ, env, clear=True), \
                    patch("pulse_playback.PulsePlayback") as playback, patch("volume_rpc.run") as run:
                card = SpeakerCard(Mock(), Mock(), config, mic_server="tcp:mic")
                card._open_output(live=True)
                playback.assert_called_once_with(sink, 2, server=server, live=True)
                run.return_value.stdout = "Volume: mono: 0 / 0% / -inf dB\n"
                self.assertEqual(card.dispatch("set_volume", {"volume": 0}),
                                 {"ret": 0, "volume": 0, "state": "ready"})
                self.assertEqual([c.kwargs["env"]["PULSE_SERVER"] for c in run.call_args_list], [server, server])
                self.assertEqual(dict(os.environ), env)

    def test_server_fallback_does_not_enable_pulse_without_a_sink(self):
        with patch.dict(os.environ, {}, clear=True), patch("pulse_playback.PulsePlayback") as playback:
            card = SpeakerCard(Mock(), Mock(), {}, mic_server="tcp:mic")
            self.assertFalse(card.pulse_sink)
            config = {"pulse_sink": "board"}
            SpeakerCard(Mock(), Mock(), config, mic_server="tcp:mic")._open_output(False)
            playback.assert_called_with("board", 2, server="tcp:mic", live=False)
            os.environ["PULSE_SERVER"] = "unix:/old"
            SpeakerCard(Mock(), Mock(), config, mic_server="tcp:mic")._open_output(False)
            playback.assert_called_with("board", 2, server="unix:/old", live=False)

    def test_volume_works_without_importing_the_native_speech_card(self):
        link = Mock()
        link.request.return_value = {"ret": 0, "volume": 32}
        with patch.dict(sys.modules, {"tts": None}), patch.dict(os.environ, {}, clear=True):
            sys.modules.pop("volume_rpc", None)
            from volume_rpc import RobotVolume

            volume = RobotVolume(link, 2)
            self.assertEqual(volume.call("set_volume", {"volume": 32}), link.request.return_value)
            with self.assertRaises(ValueError):
                volume.call("set_volume", {"volume": False})
            link.request.assert_called_once_with("tts", ("set_volume", {"volume": 32}), 2)

    def test_volume_uses_shared_tts_services_and_checks_mismatched_readback(self):
        from tts import TtsSession

        link = Mock()
        with patch.dict(os.environ, {"Q1_PULSE_PLAYBACK_SINK": ""}):
            card = SpeakerCard(Mock(), link, {})
        link.request.return_value = {"ret": 0, "volume": 0}
        self.assertEqual(card.dispatch("set_volume", {"volume": 0}),
                         {"ret": 0, "volume": 0, "state": "ready"})
        link.request.assert_called_once_with("tts", ("set_volume", {"volume": 0}), 2.5)
        for level in (True, None, -1, 101, "30"):
            with self.subTest(level=level), self.assertRaisesRegex(ValueError, "volume"):
                card.dispatch("set_volume", {"volume": level})
        self.assertEqual(link.request.call_count, 1)
        # Firmware may return an in-range volume that differs from the one requested.
        response = Mock(audio_volume=35)
        response.response.header.code = 0
        response.response.status.value = 1
        link.request.return_value = TtsSession.result("set_volume", {"volume": 30}, response)
        result = card.dispatch("set_volume", {"volume": 30})
        self.assertEqual(result, {**link.request.return_value, "state": "error",
                                  "message": "Q1 volume request failed (volume_not_applied). "
                                             "Read the current volume before retrying."})
        self.assertEqual(result["error"], "volume_not_applied")
        link.request.return_value = {"state": "unknown", "message": "timeout"}
        self.assertEqual(card.dispatch("set_volume", {"volume": 30}),
                         {"ret": 1, "error": "unknown", "message": "timeout",
                          "execution_uncertain": True, "state": "error"})
        link.request.return_value = TtsSession.result("get_volume", {}, response)
        self.assertEqual(card.dispatch("get_volume", {}), {"ret": 0, "volume": 35, "state": "ready"})
        link.request.assert_called_with("tts", ("get_volume", {}), 2.5)
        for reply in ({"message": "busy"}, {"ret": 1}, {"ret": 0, "volume": True}, {"ret": 0, "volume": 101}):
            link.request.return_value = reply
            self.assertEqual(card.dispatch("get_volume", {})["state"], "error")

    def test_pulse_volume_bypasses_vendor_services(self):
        link = Mock()
        with patch.dict(os.environ, {"Q1_PULSE_PLAYBACK_SINK": "local"}):
            card = SpeakerCard(Mock(), link, {})
        with patch("volume_rpc.run") as run:
            run.return_value.stdout = "Volume: mono: 32768 / 50% / -18.06 dB\n"
            self.assertEqual(card.dispatch("set_volume", {"volume": 50}),
                             {"ret": 0, "volume": 50, "state": "ready"})
            self.assertEqual([call.args[0] for call in run.call_args_list],
                             [["pactl", "set-sink-volume", "local", "50%"],
                              ["pactl", "get-sink-volume", "local"]])
        link.request.assert_not_called()

    def test_pulse_checks_each_channel_against_requested_volume(self):
        with patch.dict(os.environ, {"Q1_PULSE_PLAYBACK_SINK": "local"}):
            card = SpeakerCard(Mock(), Mock(), {})
        with patch("volume_rpc.run") as run:
            for left, right in ((35, 35), (30, 25), (101, 101)):
                with self.subTest(left=left, right=right):
                    run.return_value.stdout = (
                        f"Volume: left: {round(left * 65536 / 100)} / {left}% / -18 dB, "
                        f"right: {round(right * 65536 / 100)} / {right}% / -18 dB\\n")
                    result = card.dispatch("set_volume", {"volume": 30})
                    self.assertEqual((result["ret"], result["state"]), (1, "error"))
                    self.assertTrue(result["error"] and result["message"])
                    self.assertTrue(result["execution_uncertain"])
            from tts import NativeTtsCard
            speech = NativeTtsCard(card.volume.link, speaker=card, volume=card.volume)
            self.assertIs(speech.volume, card.volume)
            for tool in (card, speech):
                self.assertEqual(tool.dispatch("get_volume", {})["volume"], 100)
                self.assertEqual(tool.dispatch("set_volume", {"volume": 100})["ret"], 1)
            speech.stop()
            self.assertEqual(speech.dispatch("get_volume", {})["error"], "stopped")
            card.volume.link.request.assert_not_called()

    def test_pause_discards_queued_audio_and_the_block_in_preroll(self):
        output = Mock(target_buffer_ms=48)
        stream = Stream(lambda: output, live=True, open_immediately=True)
        self.addCleanup(stream.close)
        waiting = threading.Event()
        wait = stream.stopping.wait

        def hold_preroll(seconds):
            waiting.set()
            return wait(2)

        with patch.object(stream.stopping, "wait", side_effect=hold_preroll):
            stream.offer(_make_chunk(bytes(4096)))
            self.assertTrue(waiting.wait(2))
            stream.pause()
            stream.offer(_make_chunk(bytes(2048)))  # Audio arriving during TTS is dropped and counted.
        self.assertTrue(stream.blocks.empty())
        self.assertEqual((stream.received, stream.dropped), (2048, 3072))
        self.assertIsNone(stream.playback_buffer_ms)
        output.sendall.assert_not_called()

    def test_speech_pause_and_resume_keep_the_audio_subscription(self):
        card = SpeakerCard(Mock(), Mock(), {})
        self.addCleanup(card.stop)
        card.topic = "/test/pcm"
        output = Mock(target_buffer_ms=None)
        stream = card.stream = Stream(lambda: output)
        card.pause_for_speech("native")
        self.assertEqual(card.dispatch("info", {})["state"], "paused")
        card.finish_speech("native")
        self.assertEqual(card.dispatch("info", {})["state"], "running")
        self.assertIs(card.stream, stream)
        self.assertEqual(card.topic, "/test/pcm")

    def test_slow_connection_cannot_block_speech_or_replay_old_pcm(self):
        entered, release, sent = threading.Event(), threading.Event(), threading.Event()
        old, fresh = Mock(), Mock()
        fresh.sendall.side_effect = lambda pcm: sent.set()

        def connect():
            if entered.is_set():
                return fresh
            entered.set()
            release.wait(4)
            return old

        for stop in (False, True):
            with self.subTest(stop=stop):
                entered.clear()
                release.clear()
                sent.clear()
                card = SpeakerCard(Mock(), Mock(), {})
                stream = card.stream = Stream(connect)
                writer = stream.thread
                try:
                    stream.offer(_make_chunk(bytes(640)))
                    self.assertTrue(entered.wait(2))
                    card.pause_for_speech("test")
                    self.assertTrue(writer.is_alive())
                    self.assertEqual(card.dispatch("info", {})["state"], "paused")
                    card.finish_speech("test")
                    self.assertIs(stream.thread, writer)
                    if stop:
                        card.stop()
                    release.set()
                    writer.join(2)
                    self.assertFalse(writer.is_alive())
                    old.sendall.assert_not_called()
                    self.assertIsNone(stream.playback_buffer_ms)
                    self.assertIsNone(stream.output)
                    if stop:
                        self.assertIs(stream.thread, writer)
                    else:
                        stream.offer(_make_chunk(bytes(640)))
                        self.assertTrue(sent.wait(2))
                finally:
                    release.set()
                    card.stop()

    def test_info_exposes_writer_failure_until_a_successful_write(self):
        card = SpeakerCard(Mock(), Mock(), {})
        output = Mock()
        output.sendall.side_effect = [OSError("unavailable"), None]
        failed, recovered = threading.Event(), threading.Event()
        output.close.side_effect = failed.set
        stream = card.stream = Stream(lambda: output)
        self.addCleanup(card.stop)
        stream.offer(_make_chunk(bytes(640)))
        self.assertTrue(failed.wait(2))
        info = card.dispatch("info", {})
        self.assertEqual(info["state"], "error")
        self.assertIn("unavailable", info["error"])
        self.assertTrue(stream.thread.is_alive())
        output.close.side_effect = recovered.set
        time.sleep(1.05)  # Wait out the writer's retry delay.
        stream.offer(_make_chunk(bytes(640)))
        stream.offer(_make_chunk(MOTUS_AUDIO_EOF))
        self.assertTrue(recovered.wait(2))
        self.assertEqual(card.dispatch("info", {})["state"], "running")

    def test_native_speech_holds_pcm_until_the_last_terminal_event(self):
        from tts import NativeTtsCard

        link = Mock(mp=multiprocessing.get_context("spawn"))
        card = SpeakerCard(Mock(), link, {})
        speech = NativeTtsCard(link, speaker=card)
        first, second = Mock(target_buffer_ms=48), Mock(target_buffer_ms=48)
        consumed = threading.Event()

        def write(pcm):
            consumed.set()
            return len(pcm)

        first.sendall.side_effect = second.sendall.side_effect = write
        opened = Mock(side_effect=[first, second])
        card.topic = "/remote_control/mic"
        card.stream = Stream(opened, live=True, open_immediately=True)
        self.addCleanup(card.stop)
        frame = _make_chunk(struct.pack("<h", 700) * 512)
        card.stream.offer(frame)
        self.assertTrue(consumed.wait(2))
        consumed.clear()

        def accept(kind, request, timeout, **kwargs):
            first.close.assert_called_once()
            self.assertFalse(card.stream.thread.is_alive())
            request[1]["_completion"].send({"state": "completed"})
            return {"ret": 0}

        link.request.side_effect = accept
        a, b = [speech.dispatch("speak", {"text": text})["action_id"] for text in ("one", "two")]
        self.assertEqual(card.dispatch("info", {})["state"], "paused")
        self.assertEqual(card.dispatch("start", {"input_topic": card.topic})["state"], "error")
        card.stream.offer(_make_chunk(bytes(1024)))
        with patch("acp.acp_notify") as notify, patch("acp.Thread", side_effect=RuntimeError):
            speech.response_sent(b)
            self.assertEqual(card.dispatch("info", {})["state"], "paused")
            speech.response_sent(a)
            self.assertEqual(notify.call_count, 2)
        self.assertEqual(card.dispatch("info", {})["state"], "running")
        card.stream.offer(frame)
        self.assertTrue(consumed.wait(2))
        self.assertEqual(second.sendall.call_count, 1)
        self.assertEqual(struct.unpack("<h", second.sendall.call_args.args[0][-2:])[0], 700)

    def test_rejected_speech_releases_pcm_and_stop_prevents_resume(self):
        from tts import NativeTtsCard

        link = Mock(mp=multiprocessing.get_context("spawn"))
        card = SpeakerCard(Mock(), link, {})
        speech = NativeTtsCard(link, speaker=card)
        card.stream = Stream(Mock())
        self.addCleanup(card.stop)
        link.request.return_value = {"ret": 1, "error": "vendor_rejected"}
        self.assertEqual(speech.dispatch("speak", {"text": "one"})["ret"], 1)
        self.assertEqual(card.dispatch("info", {})["state"], "running")
        link.request.return_value = {"ret": 1, "execution_uncertain": True}
        action = speech.dispatch("speak", {"text": "two"})["action_id"]
        self.assertEqual(card.dispatch("info", {})["state"], "paused")
        card.topic = "/test/mic"
        stopped = card.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual(stopped["topic_in"], [])
        self.assertFalse(stopped["output_open"])
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        self.assertIn(action, card.speech_traces)
        self.assertEqual(card.dispatch("start", {"input_topic": "/test/mic"})["state"], "error")
        # No writer remains, so EOF must also release ownership.
        with patch("acp.acp_notify"), patch("acp.Thread", side_effect=RuntimeError):
            speech.response_sent(action)
        self.assertEqual(card.dispatch("info", {})["state"], "idle")
        self.assertFalse(card.speech_traces)

    def test_speaker_endpoint_follows_wired_q1_or_override(self):
        with patch.dict(os.environ, {"Q1_ROBOT_IP": "10.1.1.100", "Q1_SPEAKER_HOST": "",
                                     "Q1_PULSE_PLAYBACK_SINK": ""}):
            card = SpeakerCard(SimpleNamespace(), Mock(), {"host": "", "port": 6001, "timeout_s": 2})
            addresses = {"eno1": ("10.1.1.99", "255.255.255.0")}
            with patch("sdk_network.source_address", side_effect=["10.1.1.99", "10.1.1.100"]), \
                    patch("sdk_network.interface_addresses", return_value=addresses), \
                    patch("sdk_network.is_wired_port", return_value=True), patch("builtins.print") as log:
                self.assertEqual(card._tcp_endpoint(), (("10.1.1.100", 6001), ("10.1.1.99", 0)))
                self.assertEqual(card._tcp_endpoint(), (("127.0.0.1", 6001), None))
                log.assert_not_called()
            with patch("sdk_network.wired_endpoint", side_effect=RuntimeError("no wired route")), \
                    patch("speaker.socket.create_connection") as connect:
                with self.assertRaisesRegex(OSError, "no wired route"):
                    card._open_output(live=True)
                connect.assert_not_called()

        with patch.dict(os.environ, {"Q1_SPEAKER_HOST": "10.1.1.108"}, clear=False):
            card = SpeakerCard(SimpleNamespace(), Mock(), {"host": "", "port": 6001, "timeout_s": 2})
            self.assertEqual(card._tcp_endpoint(), (("10.1.1.108", 6001), None))

    def test_canvas_start_connects_before_subscribing_and_reuses_the_socket(self):
        modules = {name: Mock() for name in ("audio_msgs.msg", "rclpy.node", "rclpy.qos",
                                            "rclpy.exceptions", "rclpy.validate_full_topic_name")}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {"Q1_SPEAKER_HOST": "10.1.1.108"}, clear=True), \
                patch("speaker.socket.create_connection") as connect:
            card = SpeakerCard(Mock(), Mock(), {})
            self.addCleanup(card.stop)
            card._tcp_endpoint = Mock(return_value=(("10.1.1.100", 6001), ("10.1.1.99", 0)))
            topic = {"input_topic": "/remote_control/mic", "instance_id": "speaker-1"}
            output = Mock(target_buffer_ms=None)
            sent = threading.Event()
            written = bytearray()

            def send(pcm):
                written.extend(pcm)
                if len(written) >= 3072:
                    sent.set()

            output.sendall.side_effect = send
            connect.side_effect = [output, output]
            reply = card.dispatch("start", topic)
            self.assertEqual(reply["state"], "ready")
            self.assertTrue(reply["output_open"])
            self.assertTrue(reply["live"])
            self.assertFalse(card.stream.live_pulse)
            self.assertEqual(card.dispatch("start", topic)["state"], "ready")
            card.stream.offer(_make_chunk(bytes(1024)))
            self.assertTrue(sent.wait(1))
            self.assertEqual(written, bytes(3072))
            self.assertEqual(connect.call_count, 1)
            for attempt in connect.call_args_list:
                self.assertEqual(attempt.args[0], ("10.1.1.100", 6001))
                self.assertEqual(attempt.kwargs["source_address"], ("10.1.1.99", 0))
            card.stop()
            output.close.assert_called_once()
            connect.side_effect = OSError("Network is unreachable")
            failed = card.dispatch("start", topic)
            self.assertEqual(failed["state"], "error")
            self.assertIn("10.1.1.100:6001", failed["error"])
            self.assertIn("Network is unreachable", failed["error"])
            self.assertIsNone(card.stream)
            self.assertEqual(card.ros.executor_core.add_node.call_count, 1)

    def test_paced_pulse_start_connects_before_subscribing(self):
        modules = {name: Mock() for name in ("audio_msgs.msg", "rclpy.node", "rclpy.qos",
                                            "rclpy.exceptions", "rclpy.validate_full_topic_name")}
        with patch.dict(sys.modules, modules):
            card = SpeakerCard(Mock(), Mock(), {"pulse_sink": "board", "pulse_server": "tcp:board"})
            self.addCleanup(card.stop)
            output = Mock(target_buffer_ms=None)
            with patch.object(card, "_open_output", return_value=output) as open_output:
                reply = card.dispatch("start", {"input_topic": "/files/audio"})
            self.assertEqual(reply["state"], "ready")
            self.assertFalse(reply["live"])
            self.assertTrue(reply["output_open"])
            open_output.assert_called_once_with(False)

    def test_stop_cancels_pending_start(self):
        modules = {name: Mock() for name in ("audio_msgs.msg", "rclpy.node", "rclpy.qos",
                                            "rclpy.exceptions", "rclpy.validate_full_topic_name")}
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {}, clear=True):
            card = SpeakerCard(Mock(), Mock(), {})
            entered, release = threading.Event(), threading.Event()
            output = Mock(target_buffer_ms=None)

            def slow_open(live):
                entered.set()
                release.wait(2)
                return output

            card._open_output = slow_open
            result = {}
            worker = threading.Thread(target=lambda: result.update(card.dispatch("start", {"input_topic": "/mic"})))
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertEqual(card.dispatch("stop", {})["state"], "idle")
            finally:
                release.set()
                worker.join(2)
            self.assertEqual(result["state"], "error")
            output.close.assert_called_once()
            card.ros.executor_core.add_node.assert_not_called()

    def test_wired_start_waits_for_board_audio_and_restores_socket_timeout(self):
        with patch.dict(os.environ, {}, clear=True):
            card = SpeakerCard(Mock(), Mock(), {"timeout_s": 3})
        card._tcp_endpoint = Mock(return_value=(("10.1.1.100", 6001), ("10.1.1.99", 0)))
        output = Mock()
        with patch("speaker.socket.create_connection", side_effect=[ConnectionRefusedError(), output]) as connect, \
                patch("pulse_playback.PulsePlayback", side_effect=OSError("not ready")):
            self.assertIs(card._open_output(True), output)
        self.assertEqual(connect.call_count, 2)
        self.assertLess(connect.call_args.args[1], 2.0)
        self.assertEqual(connect.call_args.kwargs["source_address"], ("10.1.1.99", 0))
        output.settimeout.assert_called_once_with(3)
        if hasattr(socket, "TCP_USER_TIMEOUT"):
            output.setsockopt.assert_called_once_with(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, 2000)

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux Q1 socket hangup detection")
    def test_idle_board_restart_reconnects_before_sending_first_block(self):
        old, board = socket.socketpair()
        fresh, restarted = socket.socketpair()
        for sock in (old, board, fresh, restarted):
            self.addCleanup(sock.close)
            sock.settimeout(1)
        connect = Mock(side_effect=[old, fresh])
        stream = Stream(connect, connect_tcp=True)
        self.addCleanup(stream.close)
        board.close()
        stream.offer(_make_chunk(bytes(BLOCK_BYTES)))
        self.assertEqual(restarted.recv(3 * BLOCK_BYTES, socket.MSG_WAITALL), bytes(3 * BLOCK_BYTES))
        self.assertEqual(connect.call_count, 2)
        self.assertEqual(stream.dropped, 0)

    def test_wired_refusal_still_fails_when_start_budget_expires(self):
        with patch.dict(os.environ, {}, clear=True), patch("speaker.socket.create_connection") as connect:
            card = SpeakerCard(Mock(), Mock(), {"timeout_s": 0.15})
            card._tcp_endpoint = Mock(return_value=(("10.1.1.100", 6001), ("10.1.1.99", 0)))
            connect.side_effect = ConnectionRefusedError()
            with patch("pulse_playback.PulsePlayback", side_effect=OSError("not ready")), \
                    self.assertRaisesRegex(OSError, r"10\.1\.1\.100:6001 failed: .*4713.*not ready"):
                card._open_output(True)

    def test_default_wired_link_uses_the_same_boards_native_playback_when_6001_is_closed(self):
        with patch.dict(os.environ, {}, clear=True), \
                patch("speaker.socket.create_connection", side_effect=ConnectionRefusedError()), \
                patch("pulse_playback.PulsePlayback") as pulse:
            card = SpeakerCard(Mock(), Mock(), {})
            card._tcp_endpoint = Mock(return_value=(("10.1.1.100", 6001), ("10.1.1.99", 0)))
            pulse.return_value.target_buffer_ms = 48
            stream = Stream(lambda: card._open_output(True), live=True, connect_tcp=True)
            self.addCleanup(stream.close)
            self.assertTrue(stream.live_pulse)
            self.assertIs(stream.output, pulse.return_value)
            self.assertEqual(pulse.call_args.args[0], "alsa_output.platform-ad82128b-sound.stereo-fallback")
            self.assertEqual(pulse.call_args.kwargs, {"server": "tcp:10.1.1.100:4713", "live": True})
            self.assertFalse(card.volume.pulse_sink)  # Native Q1 volume stays on the vendor link.

    def test_refused_custom_endpoints_never_redirect_to_pulse(self):
        with patch.dict(os.environ, {}, clear=True), \
                patch("speaker.socket.create_connection", side_effect=ConnectionRefusedError()), \
                patch("pulse_playback.PulsePlayback") as pulse:
            for config in ({"host": "10.1.1.108"}, {"port": 7000}, {}):
                card = SpeakerCard(Mock(), Mock(), config)
                if not card.configured_host:
                    source = ("10.1.1.99", 0) if config else None
                    card._tcp_endpoint = Mock(return_value=(("10.1.1.100", card.port), source))
                with self.assertRaises(OSError):
                    card._open_output(False)
            pulse.assert_not_called()

    @staticmethod
    def _mock_pulse():
        pa = Mock()
        pa.pa_threaded_mainloop_start.return_value = 0
        pa.pa_context_connect.return_value = 0
        pa.pa_context_get_state.return_value = 4  # PA_CONTEXT_READY
        pa.pa_stream_connect_playback.return_value = 0
        pa.pa_stream_get_state.return_value = 2  # PA_STREAM_READY
        pa.pa_stream_get_device_name.return_value = b"test-sink"
        pa.pa_stream_get_buffer_attr.return_value = None
        return pa

    def test_pulse_drain_releases_operation_and_cancels_only_on_timeout(self):
        pa = self._mock_pulse()
        with patch("pulse_playback._pulse", return_value=pa):
            output = PulsePlayback("test-sink", timeout=0.02, server="", live=False)
        self.addCleanup(output.close)
        results = iter([1, 0, None])

        def drain(_stream, callback, _data):
            result = next(results)
            if result is not None:
                callback(None, result, None)
            return 42

        pa.pa_stream_drain.side_effect = drain
        output.drain()
        with self.assertRaisesRegex(OSError, "finish playback"):
            output.drain()
        pa.pa_operation_cancel.assert_not_called()
        with self.assertRaises(TimeoutError):
            output.drain()
        pa.pa_operation_cancel.assert_called_once_with(42)
        self.assertEqual(pa.pa_operation_unref.call_count, 3)

    def test_pulse_setup_failure_releases_stream_context_and_loop(self):
        pa = self._mock_pulse()
        pa.pa_stream_get_device_name.return_value = b"unexpected"
        with patch("pulse_playback._pulse", return_value=pa), self.assertRaisesRegex(OSError, "not assigned"):
            PulsePlayback("test-sink", timeout=0.1, server="", live=True)
        pa.pa_stream_unref.assert_called_once_with(pa.pa_stream_new.return_value)
        pa.pa_context_unref.assert_called_once_with(pa.pa_context_new.return_value)
        pa.pa_threaded_mainloop_free.assert_called_once_with(pa.pa_threaded_mainloop_new.return_value)

    def test_pulse_partial_write_deadline_and_next_block(self):
        pa = self._mock_pulse()
        writes = []

        def write(_stream, data, size, *_):
            writes.append(ctypes.string_at(data, size))
            return 0

        pa.pa_stream_write.side_effect = write
        with patch("pulse_playback._pulse", return_value=pa), patch("pulse_playback.time") as clock:
            clock.monotonic.return_value = 10.0
            output = PulsePlayback("test-sink", timeout=0.05, server="unix:/board", live=False)
            self.assertEqual(pa.pa_context_connect.call_args.args[1], b"unix:/board")
            self.addCleanup(output.close)
            # Eight bytes of room fit one complete six-byte resampled input sample.
            pa.pa_stream_writable_size.side_effect = [8, 0, 0, 12]

            def expire_timeout(seconds):
                clock.monotonic.return_value += seconds

            with patch.object(output._writable, "wait", side_effect=expire_timeout) as wait:
                first = bytes(range(12))
                following = bytes(range(12, 24))
                self.assertEqual(output.sendall(first), 6)
                self.assertEqual(output.sendall(following), 12)
                wait.assert_called_once()
                self.assertAlmostEqual(wait.call_args.args[0], 0.05)
        self.assertEqual(writes, [first[:6], following])

    @unittest.skipUnless(HAS_Q1_ROS, "requires the Q1 driver image with ROS 2 and aimdk_msgs")
    def test_mcp_to_robot_audio(self):
        streams = queue.Queue()
        volume = 26
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            mcp_port = reservation.getsockname()[1]

        class Sink(socketserver.StreamRequestHandler):
            def handle(self):
                self.request.settimeout(5)
                data = self.rfile.read()
                if data:
                    streams.put(data)
                    received.set()

        def respond(request, response):
            nonlocal volume
            if isinstance(request, SetVolume.Request):
                volume = request.audio_volume
            response.response.status.value = CommonState.SUCCESS
            response.audio_volume = volume
            return response

        def rpc(method, *, error_code=None, **params):
            request = Request(f"http://127.0.0.1:{mcp_port}/mcp", headers={"Content-Type": "application/json"},
                              data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": method,
                                               "params": params}).encode())
            with urlopen(request, timeout=20) as response:
                payload = json.load(response)
            if error_code is not None:
                self.assertEqual(payload["error"]["code"], error_code)
                return
            self.assertNotIn("error", payload)
            return payload["result"]

        def call(action, **args):
            return json.loads(rpc("tools/call", name="speaker",
                                  arguments={"action": action, **args})["content"][0]["text"])

        with socketserver.TCPServer(("127.0.0.1", 0), Sink) as sink, tempfile.TemporaryDirectory() as folder:
            sink.timeout = 5
            robot_domain, core_domain = reserve_dds_domains(self)
            ros = DualDomainROS2(robot_domain, core_domain)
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
            config.write_text(json.dumps({"mcp_port": mcp_port, "ros_namespace": "test_q1",
                                          "ros": {"robot_domain_id": robot_domain, "core_domain_id": core_domain},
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
                # The shared link discovers all vendor clients before accepting work.
                deadline = time.monotonic() + 30
                while (reply := call("get_volume")).get("state") == "error" and time.monotonic() < deadline:
                    time.sleep(0.1)
                self.assertEqual(reply, {"ret": 0, "volume": 26, "state": "ready"})
                self.assertEqual(call("set_volume", volume=0), {"ret": 0, "volume": 0, "state": "ready"})
                rpc("tools/call", name="speaker", arguments={"action": "set_volume", "volume": 101},
                    error_code=-32602)
                self.assertEqual(call("get_volume")["volume"], 0)
                self.assertEqual(call("start", input_topic="/bad topic")["state"], "error")
                args = {"input_topic": topic}
                started = call("start", **args)
                self.assertEqual(started["state"], "ready")
                self.assertFalse(started["live"])
                self.assertFalse(call("info")["live"])
                self.assertNotIn("configSchema", tools["speaker"])
                actions = set(tools["speaker"]["inputSchema"]["properties"]["action"]["enum"])
                self.assertNotIn("interrupt", actions)
                self.assertIn("get_volume", actions)
                self.assertIn("set_volume", actions)
                deadline = time.monotonic() + 6
                while not audio.get_subscription_count() and time.monotonic() < deadline:
                    time.sleep(0.05)
                self.assertTrue(audio.get_subscription_count(), "driver did not subscribe to AudioChunk")

                received = threading.Event()

                def receive_audio():
                    while not received.is_set():
                        sink.handle_request()

                receiver = threading.Thread(target=receive_audio)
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
                    received.set()
                    try:
                        self.assertEqual(call("stop")["state"], "idle")
                    finally:
                        receiver.join(timeout=6)
                        self.assertFalse(receiver.is_alive())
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
