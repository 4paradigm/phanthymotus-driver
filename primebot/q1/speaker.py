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
        self.blocks = queue.Queue(maxsize=LIVE_MAX_BLOCKS if live else 200)
        self.stopping = Event()
        self.received = self.sent = self.dropped = self.invalid = 0
        self.last_input_at = None
        self.next_live_at = None
        self.max_input_gap_ms = 0.0
        self.max_queue_wait_ms = 0.0
        self.max_output_write_ms = 0.0
        self.output_write_timeouts = 0
        output = open_output() if open_immediately else None
        self.playback_buffer_ms = getattr(output, "target_buffer_ms", None)
        self.output_open = output is not None
        self.error = ""
        self.thread = Thread(target=self.run, args=(output,), name="q1-pcm-output", daemon=True)
        try:
            self.thread.start()
        except RuntimeError:
            if output is not None:
                output.close()
            raise

    def close(self):
        self.stopping.set()
        self.thread.join()

    def offer(self, msg):
        if self.stopping.is_set():
            return
        size = len(msg.data)
        if not size:
            return
        if msg.format not in PCM_FORMATS or size % 2 or size > INPUT_BYTES_PER_SECOND:
            self.invalid += 1
            return
        pcm = bytes(msg.data)
        marker = pcm == EOF_MARKER
        received_at = arrival = time.monotonic()
        if not marker:
            self.received += size // 2
            if self.live:
                if self.last_input_at is not None:
                    self.max_input_gap_ms = max(self.max_input_gap_ms, 1000 * (arrival - self.last_input_at))
                self.last_input_at = arrival
                stamp = getattr(getattr(msg, "header", None), "stamp", None)
                if stamp is not None and (stamp.sec or stamp.nanosec):
                    stamped_at = stamp.sec * 1_000_000_000 + stamp.nanosec
                    lag_ns = time.time_ns() - stamped_at
                    if 0 < lag_ns <= MAX_STAMP_AGE_NS:
                        arrival -= lag_ns / 1_000_000_000
                if received_at - arrival > LIVE_MAX_QUEUE_AGE_S:
                    self.dropped += size // 2
                    return
                if self.next_live_at is not None:
                    arrival = max(arrival, self.next_live_at)
        elif self.live:
            self.next_live_at = None
        block_bytes = LIVE_BLOCK_BYTES if self.live else BLOCK_BYTES
        for offset in range(0, size, block_bytes):
            block = None if marker else pcm[offset:offset + block_bytes]
            if self.live and block is not None:
                # Give co-arriving frames successive playout times in their wire order.
                # Bound lookahead so an overproducing sender cannot extend the delay.
                if arrival - received_at >= LIVE_MAX_BURST_S:
                    self.dropped += (size - offset) // 2
                    break
                self.next_live_at = arrival + len(block) / INPUT_BYTES_PER_SECOND
            try:
                self.blocks.put_nowait((block, arrival))
            except queue.Full:
                if not self.live:
                    if not marker:
                        self.dropped += (size - offset) // 2
                    break
                # Drop older microphone audio to recover at the live edge.
                try:
                    previous, _ = self.blocks.get_nowait()
                except queue.Empty:
                    previous = None
                if previous is not None:
                    self.dropped += len(previous) // 2
                self.blocks.put_nowait((block, arrival))
            if self.live and block is not None:
                arrival = self.next_live_at

    def run(self, output=None):
        next_send = retry_after = 0.0
        resample = Resample()

        def close_output():
            nonlocal output, next_send, resample
            try:
                if output is not None:
                    output.close()
            except OSError as exc:
                self.error = f"播放输出关闭失败：{exc}"
            finally:
                output = None
                self.output_open = False
                next_send = 0.0
                resample = Resample()

        try:
            idle = time.monotonic()
            while not self.stopping.is_set():
                try:
                    block, arrival = self.blocks.get(timeout=0.1)
                except queue.Empty:
                    if self.live or output is None or time.monotonic() - idle < 0.8:
                        continue
                    block = None  # sources without an EOF marker finish after silence on the topic
                if block is None:
                    if output is not None:
                        stopping = self.stopping.wait(max(0.0, next_send - time.monotonic()))
                        if not self.live and not stopping:
                            drain = getattr(output, "drain", None)
                            if drain is not None:
                                try:
                                    drain()
                                except OSError as exc:
                                    self.error = f"播放结束前未能清空声卡缓冲：{exc}"
                        close_output()
                    continue
                if not self.live and self.stopping.wait(max(0.0, next_send - time.monotonic())):
                    break
                now = time.monotonic()
                if now < retry_after or (self.live and now - arrival > LIVE_MAX_QUEUE_AGE_S):
                    self.dropped += len(block) // 2
                    continue
                idle = now
                try:
                    if output is None:
                        output = self.open_output()
                        self.playback_buffer_ms = getattr(output, "target_buffer_ms", None)
                        self.output_open = True
                    queue_wait = time.monotonic() - arrival
                    if self.live and queue_wait > LIVE_MAX_QUEUE_AGE_S:
                        self.dropped += len(block) // 2
                        continue
                    pcm = resample.convert(block)
                    write_started = time.monotonic()
                    try:
                        accepted = output.sendall(pcm)
                    except TimeoutError:
                        self.output_write_timeouts += 1
                        raise
                    finally:
                        write_ms = 1000 * (time.monotonic() - write_started)
                        self.max_output_write_ms = max(self.max_output_write_ms, write_ms)
                except OSError as exc:
                    self.error = f"播放输出连接或写入失败：{exc}"
                    self.dropped += len(block) // 2
                    close_output()
                    retry_after = time.monotonic() + 1.0
                    continue
                self.error = ""
                self.max_queue_wait_ms = max(self.max_queue_wait_ms, 1000 * queue_wait)
                accepted = len(pcm) if accepted is None else accepted
                if accepted < len(pcm):
                    self.output_write_timeouts += 1
                    self.dropped += (len(pcm) - accepted) // 6
                self.sent += accepted // 2
                if not self.live:
                    # File/TTS input can arrive in bursts; the browser already paces live PCM.
                    deadline = (next_send if now - next_send < 0.05 else now) + len(block) / INPUT_BYTES_PER_SECOND
                    next_send = max(deadline, time.monotonic())
        except Exception as exc:
            self.error = f"播放线程停止：{exc}"
            logging.exception("PCM output stopped")
        finally:
            close_output()


class SpeakerCard:
    PREFIX = "speaker"

    def __init__(self, ros, robot_domain, config):
        self.ros = ros
        self.configured_host = (os.environ.get("Q1_SPEAKER_HOST") or config.get("host") or "").strip()
        self.port = int(config.get("port", 6001))
        self.timeout = float(config.get("timeout_s", 2))
        self.pulse_sink = os.environ.get("Q1_PULSE_PLAYBACK_SINK", "")
        profile = os.environ.get("Q1_FASTDDS_PROFILE", "")
        self.volume = RobotVolume(robot_domain, profile, self.timeout, pulse_sink=self.pulse_sink)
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
            "output_open": stream.output_open if stream else False,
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
