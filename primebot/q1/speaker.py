"""Play Motus PCM-16k through the PrimeBot Q1 speaker."""

from array import array
import logging
import os
import queue
import socket
import sys
import time
from threading import Event, Lock, Thread

from common.vendor_runtime import action_schema, tool
from volume_rpc import RobotVolume, SpeakerError

FORMAT = "audio/pcm-16k"
PCM_FORMATS = {FORMAT, "pcm_16k_16bit_mono"}
EOF_MARKER = b"\x01\x00\xff\xff\x01\x00\xff\xff"
OUTPUT_RATE = 48000
INPUT_BYTES_PER_SECOND = 32000  # 16 kHz mono S16LE.
BLOCK_BYTES = 640  # 20 ms of mono PCM16 at 16 kHz
LIVE_MIC_TOPIC = "/remote_control/mic"
LIVE_BLOCK_BYTES = 1024  # One 32 ms remote_mic frame.
LIVE_MAX_QUEUE_AGE_S = 0.08
LIVE_PULSE_PREROLL_S = 0.112  # Absorb a late Wi-Fi burst before the first write.
LIVE_PULSE_QUEUE_LIMIT_S = 0.128  # Include the initial reserve and 16 ms scheduling slack.
LIVE_MAX_BLOCKS = 8  # One legacy 4096-sample browser burst.
LIVE_MAX_BURST_S = LIVE_MAX_BLOCKS * LIVE_BLOCK_BYTES / INPUT_BYTES_PER_SECOND
MAX_STAMP_AGE_NS = 10_000_000_000
AUDIO_INPUT = {"format": FORMAT, "message_type": "audio_msgs/msg/AudioChunk"}


class Resample:
    """Interpolate each 16 kHz sample into three 48 kHz samples across chunks."""

    previous = None

    def convert(self, pcm):
        incoming = array("h")
        incoming.frombytes(pcm)
        if sys.byteorder != "little":
            incoming.byteswap()
        output = array("h")
        last = self.previous
        for sample in incoming:
            if last is None:
                last = sample
            output.extend(((2 * last + sample) // 3, (last + 2 * sample) // 3, sample))
            last = sample
        self.previous = last
        if sys.byteorder != "little":
            output.byteswap()
        return output.tobytes()


class Stream:
    def __init__(self, open_output, *, live=False, open_immediately=False):
        self.open_output = open_output
        self.live = live
        self.preroll = live and open_immediately
        self.queue_limit = LIVE_PULSE_QUEUE_LIMIT_S if self.preroll else LIVE_MAX_QUEUE_AGE_S
        self.blocks = queue.Queue(maxsize=LIVE_MAX_BLOCKS if live else 200)
        self.stopping = Event()
        self.received = self.sent = self.dropped = self.invalid = 0
        self.last_input_at = None
        self.next_live_at = None
        self.max_input_gap_ms = 0.0
        self.max_queue_wait_ms = 0.0
        self.max_output_write_ms = 0.0
        self.output_write_timeouts = 0
        self.output = None
        self.playback_buffer_ms = None
        self.error = ""
        self.next_send = 0.0
        self.resample = Resample()
        self.thread = Thread(target=self.run, name="q1-pcm-output", daemon=True)
        if open_immediately:
            self._connect()
        try:
            self.thread.start()
        except RuntimeError:
            self._disconnect()
            raise

    def close(self):
        self.stopping.set()
        self.thread.join()

    def _arrival(self, msg, now):
        if self.last_input_at is not None:
            self.max_input_gap_ms = max(self.max_input_gap_ms, 1000 * (now - self.last_input_at))
        self.last_input_at = now
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is not None and (stamp.sec or stamp.nanosec):
            lag_ns = time.time_ns() - (stamp.sec * 1_000_000_000 + stamp.nanosec)
            if 0 < lag_ns <= MAX_STAMP_AGE_NS:
                return now - lag_ns / 1_000_000_000
        return now

    def _enqueue(self, block, arrival):
        try:
            self.blocks.put_nowait((block, arrival))
        except queue.Full:
            if not self.live:
                return False
            # Recover at the live edge by dropping the oldest microphone block.
            try:
                previous, _ = self.blocks.get_nowait()
            except queue.Empty:
                previous = None
            if previous is not None:
                self.dropped += len(previous) // 2
            self.blocks.put_nowait((block, arrival))
        return True

    def offer(self, msg):
        if self.stopping.is_set() or len(msg.data) == 0:
            return
        size = len(msg.data)
        if msg.format not in PCM_FORMATS or size % 2 or size > INPUT_BYTES_PER_SECOND:
            self.invalid += 1
            return
        pcm = bytes(msg.data)
        now = time.monotonic()
        if pcm == EOF_MARKER:
            self.next_live_at = None
            self._enqueue(None, now)
            return
        self.received += size // 2
        arrival = now
        if self.live:
            arrival = self._arrival(msg, now)
            if now - arrival > LIVE_MAX_QUEUE_AGE_S:
                self.dropped += size // 2
                return
            if self.next_live_at is not None:
                arrival = max(arrival, self.next_live_at)
        block_bytes = LIVE_BLOCK_BYTES if self.live else BLOCK_BYTES
        for offset in range(0, size, block_bytes):
            block = pcm[offset:offset + block_bytes]
            # Keep the order of co-arriving frames, with at most one burst of lookahead.
            if (self.live and arrival - now >= LIVE_MAX_BURST_S) or not self._enqueue(block, arrival):
                self.dropped += (size - offset) // 2
                break
            if self.live:
                arrival += len(block) / INPUT_BYTES_PER_SECOND
                self.next_live_at = arrival

    def _connect(self):
        self.output = self.open_output()
        self.playback_buffer_ms = getattr(self.output, "target_buffer_ms", None)

    def _disconnect(self, *, finish=False):
        if self.output is None:
            return
        if finish and not self.live and not self.stopping.wait(max(0.0, self.next_send - time.monotonic())):
            drain = getattr(self.output, "drain", None)
            if drain:
                try:
                    drain()
                except OSError as exc:
                    self.error = f"播放结束前未能清空声卡缓冲：{exc}"
        try:
            self.output.close()
        except OSError as exc:
            self.error = f"播放输出关闭失败：{exc}"
        finally:
            self.output = None
            self.next_send = 0.0
            self.resample = Resample()

    def _write(self, block, arrival, now):
        if self.output is None:
            self._connect()
        queue_wait = time.monotonic() - arrival
        if self.live and queue_wait > self.queue_limit:
            self.dropped += len(block) // 2
            return
        pcm = self.resample.convert(block)
        started = time.monotonic()
        try:
            accepted = self.output.sendall(pcm)
        except TimeoutError:
            self.output_write_timeouts += 1
            raise
        finally:
            self.max_output_write_ms = max(self.max_output_write_ms, 1000 * (time.monotonic() - started))
        self.error = ""
        self.max_queue_wait_ms = max(self.max_queue_wait_ms, 1000 * queue_wait)
        # TCP sends all bytes or raises. Pulse may accept a partial block.
        accepted = len(pcm) if accepted is None else accepted
        if accepted < len(pcm):
            self.output_write_timeouts += 1
            self.dropped += (len(pcm) - accepted) // 6
        self.sent += accepted // 2
        if not self.live:
            base = self.next_send if now - self.next_send < 0.05 else now
            self.next_send = max(base + len(block) / INPUT_BYTES_PER_SECOND, time.monotonic())

    def run(self):
        retry_after = 0.0
        idle = time.monotonic()
        try:
            while not self.stopping.is_set():
                try:
                    block, arrival = self.blocks.get(timeout=0.1)
                except queue.Empty:
                    # Sources without an EOF marker finish after silence on the topic.
                    if not self.live and time.monotonic() - idle >= 0.8:
                        self._disconnect(finish=True)
                    continue
                if block is None:
                    self._disconnect(finish=True)
                    continue
                # Let incoming PCM build a small reserve once. The Pulse writer
                # then paces the stream through its writable-space callback.
                if self.preroll:
                    self.preroll = False
                    remaining = arrival + LIVE_PULSE_PREROLL_S - time.monotonic()
                    if remaining > 0 and self.stopping.wait(remaining):
                        break
                if not self.live and self.stopping.wait(max(0.0, self.next_send - time.monotonic())):
                    break
                now = time.monotonic()
                if now < retry_after or (self.live and now - arrival > self.queue_limit):
                    self.dropped += len(block) // 2
                    continue
                idle = now
                try:
                    self._write(block, arrival, now)
                except OSError as exc:
                    self.error = f"播放输出连接或写入失败：{exc}"
                    self.dropped += len(block) // 2
                    self._disconnect()
                    retry_after = time.monotonic() + 1.0
        except Exception as exc:
            self.error = f"播放线程停止：{exc}"
            logging.exception("PCM output stopped")
        finally:
            self._disconnect()


class SpeakerCard:
    PREFIX = "speaker"

    def __init__(self, ros, link, config):
        self.ros = ros
        self.configured_host = (os.environ.get("Q1_SPEAKER_HOST") or config.get("host") or "").strip()
        self.port = int(config.get("port", 6001))
        self.timeout = float(config.get("timeout_s", 2))
        self.pulse_sink = os.environ.get("Q1_PULSE_PLAYBACK_SINK", "")
        self.volume = RobotVolume(link, self.timeout, pulse_sink=self.pulse_sink)
        self.lock = Lock()
        self.node = self.stream = self.topic = None

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "订阅已连接的 PCM-16k 音频"),
            "stop": ([], "停止接收并清空播放队列"),
            "info": ([], "查看播放状态"),
            "get_volume": ([], "读取扬声器音量"),
            "set_volume": (["volume"], "设置扬声器音量"),
        }, {
            "input_topic": {"type": "string"},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100},
        })
        schema["x-resource"] = "mouth"
        schema["x-action-params"]["set_volume"]["required"] = ["volume"]
        return tool(self.PREFIX, "actuator", "启元 Q1 扬声器：播放 PCM-16k 音频流并调节音量",
                    schema, topic_in=[AUDIO_INPUT])

    def start(self):
        # The driver starts independently of the canvas. Attach only on canvas start.
        pass

    def stop(self):
        with self.lock:
            self._detach()

    def _detach(self):
        if self.node is not None:
            self.ros.executor_core.remove_node(self.node)
            self.node.destroy_node()
            self.node = None
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        self.topic = None

    def _tcp_endpoint(self):
        if self.configured_host:
            return (self.configured_host, self.port), None
        robot_ip = os.environ.get("Q1_ROBOT_IP") or "10.1.1.100"
        try:
            from sdk_network import wired_endpoint

            wired = wired_endpoint(robot_ip)
        except (OSError, RuntimeError, ValueError):
            wired = None
        if wired:
            return (robot_ip, self.port), (wired[1], 0)
        return ("127.0.0.1", self.port), None

    def _open_output(self, live):
        if self.pulse_sink:
            from pulse_playback import PulsePlayback

            return PulsePlayback(self.pulse_sink, self.timeout,
                                 write_timeout=None if live else self.timeout)
        target, source_address = self._tcp_endpoint()
        return socket.create_connection(target, self.timeout, source_address=source_address)

    def _attach(self, topic):
        from audio_msgs.msg import AudioChunk
        from rclpy.exceptions import InvalidTopicNameException
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.validate_full_topic_name import validate_full_topic_name

        if not isinstance(topic, str) or not topic.startswith("/"):
            raise SpeakerError("请连接 PCM-16k 输入话题")
        try:
            validate_full_topic_name(topic)
        except InvalidTopicNameException as exc:
            raise SpeakerError("PCM-16k 输入话题名称无效") from exc
        if topic == self.topic and self.stream.thread.is_alive():
            return
        self._detach()
        self.node = Node("primebot_q1_speaker", context=self.ros.ctx_core,
                         start_parameter_services=False)
        try:
            live = topic == LIVE_MIC_TOPIC
            self.stream = Stream(lambda: self._open_output(live), live=live,
                                 open_immediately=live and bool(self.pulse_sink))
            qos = qos_profile_sensor_data
            if live:
                qos = QoSProfile(depth=LIVE_MAX_BLOCKS, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.node.create_subscription(AudioChunk, topic, self.stream.offer, qos)
            self.ros.executor_core.add_node(self.node)
            self.topic = topic
        except Exception:
            self._detach()
            raise

    def _info(self):
        stream = self.stream
        return {
            "state": ("running" if stream.thread.is_alive() else "error") if stream else "idle",
            "topic_in": [{**AUDIO_INPUT, "topic": self.topic}] if self.topic else [],
            "output_sample_rate_hz": OUTPUT_RATE,
            "input_samples": stream.received if stream else 0,
            "output_samples": stream.sent if stream else 0,
            "dropped_input_samples": stream.dropped if stream else 0,
            "invalid_chunks": stream.invalid if stream else 0,
            "max_input_gap_ms": round(stream.max_input_gap_ms, 1) if stream else 0,
            "max_queue_wait_ms": round(stream.max_queue_wait_ms, 1) if stream else 0,
            "max_output_write_ms": round(stream.max_output_write_ms, 1) if stream else 0,
            "output_write_timeouts": stream.output_write_timeouts if stream else 0,
            "playback_buffer_ms": stream.playback_buffer_ms if stream else None,
            "output_open": stream is not None and stream.output is not None,
            "error": stream.error if stream else "",
        }

    def dispatch(self, action, args):
        try:
            if action in ("set_volume", "get_volume"):
                level = args.get("volume") if action == "set_volume" else None
                if action == "set_volume" and (type(level) is not int or not 0 <= level <= 100):
                    raise SpeakerError("音量必须是 0 到 100 的整数")
                return {"ret": 0, "volume": self.volume.call(level)}
            with self.lock:
                if action == "start":
                    self._attach(args.get("input_topic"))
                    return {**self._info(), "state": "ready"}
                elif action == "stop":
                    self._detach()
                elif action not in ("info", self.PREFIX):
                    return None
                return self._info()
        except (SpeakerError, ValueError, RuntimeError, ImportError, OSError) as error:
            return {"state": "error", "error": str(error)}
