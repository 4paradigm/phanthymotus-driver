"""Play Motus PCM-16k through the PrimeBot Q1 speaker."""

from array import array
import logging
import os
import queue
import select
import socket
import sys
import time
from threading import Event, Lock, Thread

from common.vendor_runtime import action_schema, tool
from volume_rpc import RobotVolume, SpeakerError, VOLUME_REQUEST_TIMEOUT_S

FORMAT = "audio/pcm-16k"
PCM_FORMATS = {FORMAT, "pcm_16k_16bit_mono"}
EOF_MARKER = b"\x01\x00\xff\xff\x01\x00\xff\xff"
OUTPUT_RATE = 48000
INPUT_BYTES_PER_SECOND = 32000  # 16 kHz mono S16LE.
BLOCK_BYTES = 640  # 20 ms of mono PCM16 at 16 kHz
FILE_MAX_BLOCKS = 200
LIVE_BLOCK_BYTES = 1024  # One 32 ms remote_mic frame.
LIVE_MAX_QUEUE_AGE_S = 0.08
LIVE_PULSE_PREROLL_S = 0.112  # Absorb a late Wi-Fi burst before the first write.
LIVE_PULSE_QUEUE_LIMIT_S = 0.128  # Include the initial reserve and 16 ms scheduling slack.
LIVE_BURST_BLOCKS = 8  # One legacy 4096-sample browser burst.
LIVE_OVERLAP_BLOCKS = 4  # Four extra blocks when browser bursts overlap.
LIVE_MAX_BLOCKS = LIVE_BURST_BLOCKS + LIVE_OVERLAP_BLOCKS
LIVE_BLOCK_S = LIVE_BLOCK_BYTES / INPUT_BYTES_PER_SECOND
LIVE_RESERVE_BLOCKS = 2  # Keep 64 ms against jitter when shortening pauses.
LIVE_QUIET_PEAK = 120  # Conservative pause threshold, about -49 dBFS in S16LE.
MAX_STAMP_AGE_NS = 10_000_000_000
AUDIO_INPUT = {"format": FORMAT, "message_type": "audio_msgs/msg/AudioChunk"}
DEFAULT_LIVE_TOPICS = ("/remote_control/mic",)
Q1_BUILTIN_SINK = "alsa_output.platform-ad82128b-sound.stereo-fallback"


class Resample:
    """Interpolate each 16 kHz sample into three 48 kHz samples across chunks."""

    def __init__(self):
        self.previous = None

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


def _peak(block):
    if not block:
        return 0
    samples = array("h", block)
    if sys.byteorder != "little":
        samples.byteswap()
    return max(max(samples), -min(samples))


class LiveQueue(queue.Queue):
    def __init__(self):
        super().__init__(maxsize=LIVE_MAX_BLOCKS)
        self.burst_end = 0.0
        self.recovering = False
        self.skipped_quiet = self.trimmed = 0

    def make_room(self):
        # Once a burst overflows, stop refilling the overlap reserve until
        # playback catches up. Limit eviction to the oldest four blocks.
        with self.mutex:
            depth = len(self.queue)
            if depth >= self.maxsize:
                self.recovering = True
            elif depth <= LIVE_RESERVE_BLOCKS:
                self.recovering = False
            if not self.recovering or depth < min(self.maxsize, LIVE_BURST_BLOCKS):
                return 0
            candidates = [(_peak(pcm), i) for i, (pcm, _) in enumerate(self.queue)
                          if pcm is not None and i < LIVE_OVERLAP_BLOCKS]
            if not candidates:
                candidates = [(_peak(pcm), i) for i, (pcm, _) in enumerate(self.queue)
                              if pcm is not None]
            _, index = min(candidates, default=(0, None))
            if index is None:
                return 0
            block, _ = self.queue[index]
            del self.queue[index]
            return len(block) // 2

    def skip_pause(self, block, arrival, now, buffered=False):
        if len(block) != LIVE_BLOCK_BYTES or _peak(block) > LIVE_QUIET_PEAK:
            return False
        with self.mutex:
            pending = []
            for frame, _ in self.queue:
                if frame is None:
                    break
                pending.append(frame)
        depth = sum(map(len, pending)) // LIVE_BLOCK_BYTES
        # Only credit half a block in Pulse: a previous write may already be
        # partly played by the time the next packet arrives.
        coverage = (depth + (0.5 if buffered else 0)) * LIVE_BLOCK_S
        if depth <= LIVE_RESERVE_BLOCKS or now + coverage < self.burst_end:
            return False
        if depth > LIVE_RESERVE_BLOCKS + 1 and now - arrival > LIVE_RESERVE_BLOCKS * LIVE_BLOCK_S:
            self.trimmed += len(block) // 2
        elif any(_peak(frame) > LIVE_QUIET_PEAK for frame in pending):
            self.skipped_quiet += len(block) // 2
        else:
            return False
        return True


class Stream:
    def __init__(self, open_output, *, live=False, open_immediately=False, connect_tcp=False):
        self.open_output = open_output
        self.live = live
        self.live_pulse = live and open_immediately
        self.queue_limit = LIVE_PULSE_QUEUE_LIMIT_S if self.live_pulse else LIVE_MAX_QUEUE_AGE_S
        self.input_lock = Lock()
        self.blocks = LiveQueue() if live else queue.Queue(maxsize=FILE_MAX_BLOCKS + 1)
        self.stopping = Event()
        self.resume_pending = False
        self.received = self.sent = self.dropped = self.invalid = 0
        self.last_input_at = None
        self.max_input_gap_ms = 0.0
        self.max_queue_wait_ms = 0.0
        self.max_output_write_ms = 0.0
        self.output_write_timeouts = 0
        self.output = None
        self.playback_buffer_ms = None
        self.error = ""
        self.next_send = 0.0
        self.resample = Resample()
        if open_immediately or connect_tcp:
            self._connect()
        self._start_writer()

    def _start_writer(self):
        try:
            self.writer_active = True
            self.thread = Thread(target=self.run, name="q1-pcm-output", daemon=True)
            self.thread.start()
        except RuntimeError:
            self.writer_active = False
            self._disconnect()
            raise

    def close(self):
        with self.input_lock:
            self.resume_pending = False
            self.stopping.set()
            if self.blocks.empty():
                self.blocks.put_nowait((None, 0))  # Wake an idle writer.
        output = self.output
        if isinstance(output, socket.socket):
            try:
                output.shutdown(socket.SHUT_RDWR)  # Interrupt a blocked TCP write.
            except OSError:
                pass  # Already disconnected.
        if self.thread.is_alive():
            self.thread.join(timeout=0.2)

    def pause(self):
        self.close()
        # The DDS subscription stays attached. Queued PCM is discarded before handoff.
        while True:
            try:
                block, _ = self.blocks.get_nowait()
            except queue.Empty:
                break
            if block is not None:
                self.dropped += len(block) // 2
        self.last_input_at = None
        self.playback_buffer_ms = None
        if self.live:
            with self.blocks.mutex:
                self.blocks.recovering = False
                self.blocks.burst_end = 0.0

    def resume(self):
        # Reconnect on the first fresh frame, outside the ACP completion thread.
        with self.input_lock:
            if self.writer_active:
                # A slow connect or drain is still unwinding. Never run two writers.
                self.resume_pending = True
            else:
                self._resume_locked()

    def _resume_locked(self):
        self.resume_pending = False
        self.stopping.clear()
        try:
            self._start_writer()
        except RuntimeError as exc:
            self.stopping.set()
            self.error = f"Playback resume failed: {exc}"

    def _arrival(self, msg, now):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is not None and (stamp.sec or stamp.nanosec):
            lag_ns = time.time_ns() - (stamp.sec * 1_000_000_000 + stamp.nanosec)
            if 0 < lag_ns <= MAX_STAMP_AGE_NS:
                return now - lag_ns / 1_000_000_000
        return now

    def _enqueue(self, block, arrival):
        if self.live:
            self.dropped += self.blocks.make_room()
        elif block is not None and self.blocks.qsize() >= FILE_MAX_BLOCKS:
            # Reserve the final slot for EOF so adjacent clips cannot share resampler state.
            return False
        try:
            self.blocks.put_nowait((block, arrival))
            return True
        except queue.Full:
            return False

    def offer(self, msg):
        with self.input_lock:
            if self.stopping.is_set():
                self.dropped += len(getattr(msg, "data", b"")) // 2
                return
            self._offer(msg)

    def _offer(self, msg):
        if len(msg.data) == 0:
            return
        size = len(msg.data)
        if msg.format not in PCM_FORMATS or size % 2:
            self.invalid += 1
            return
        # Bound the DDS callback even if the sender batches an entire clip.
        if size > 256 * 1024:
            self.invalid += 1
            self.dropped += size // 2
            return
        pcm = bytes(msg.data)
        now = time.monotonic()
        if pcm == EOF_MARKER:
            self.last_input_at = None
            self._enqueue(None, now)
            return
        self.received += size // 2
        arrival = now
        if self.live:
            arrival = self._arrival(msg, now)
            if now - arrival > LIVE_MAX_QUEUE_AGE_S:
                self.dropped += size // 2
                return
            # Only consecutive DDS chunks of one packet share a playback
            # clock. A late packet must not postpone the next packet.
            if self.last_input_at is not None:
                gap = now - self.last_input_at
                self.max_input_gap_ms = max(self.max_input_gap_ms, 1000 * gap)
                if gap < LIVE_BLOCK_S / 2:
                    arrival = max(arrival, self.blocks.burst_end)
            self.last_input_at = now
            horizon = now + LIVE_BURST_BLOCKS * LIVE_BLOCK_S
            self.blocks.burst_end = min(arrival + size / INPUT_BYTES_PER_SECOND, horizon)
        block_bytes = LIVE_BLOCK_BYTES if self.live else BLOCK_BYTES
        for offset in range(0, size, block_bytes):
            block = pcm[offset:offset + block_bytes]
            if not self._enqueue(block, arrival):
                self.dropped += (size - offset) // 2
                break
            if self.live:
                arrival = min(arrival + len(block) / INPUT_BYTES_PER_SECOND, horizon)

    def _connect(self):
        output = self.open_output()
        with self.input_lock:
            if not self.stopping.is_set():
                self.output = output
                self.playback_buffer_ms = getattr(output, "target_buffer_ms", None)
                if self.live and self.playback_buffer_ms is not None:
                    self.live_pulse = True
                    self.queue_limit = LIVE_PULSE_QUEUE_LIMIT_S
                elif isinstance(output, socket.socket):
                    self.live_pulse = False
                    self.queue_limit = LIVE_MAX_QUEUE_AGE_S
                return
        output.close()

    def _disconnect(self, *, finish=False):
        if self.output is None:
            return
        if finish and not self.live and not self.stopping.wait(max(0.0, self.next_send - time.monotonic())):
            drain = getattr(self.output, "drain", None)
            if drain:
                try:
                    drain()
                except OSError as exc:
                    self.error = f"Failed to drain the audio output before playback ended: {exc}"
        try:
            self.output.close()
        except OSError as exc:
            self.error = f"Playback output close failed: {exc}"
        finally:
            self.output = None
            self.next_send = 0.0
            self.resample = Resample()

    def _write(self, block, arrival, now):
        # A reboot can close an idle, preconnected stream. A TCP write after
        # FIN may still succeed locally, losing the beginning of the next clip.
        if isinstance(self.output, socket.socket) and hasattr(select, "POLLRDHUP"):
            poller = select.poll()
            poller.register(self.output, select.POLLRDHUP)
            if poller.poll(0):  # Also reports POLLERR and POLLHUP.
                self._disconnect()
        if self.output is None:
            self._connect()
        if self.stopping.is_set():
            self.dropped += len(block) // 2
            return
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
        preroll = self.live_pulse
        idle = time.monotonic()
        try:
            while not self.stopping.is_set():
                try:
                    block, arrival = self.blocks.get(timeout=0.1)
                except queue.Empty:
                    # Sources without an EOF marker finish after silence on the topic.
                    if not self.live and self.next_send and time.monotonic() - idle >= 0.8:
                        self._disconnect(finish=True)
                    continue
                if block is None:
                    self._disconnect(finish=True)
                    continue
                # A full 256 ms burst already supplies the initial reserve.
                if preroll:
                    preroll = False
                    self.stopping.wait(max(0, arrival + LIVE_BLOCK_S - time.monotonic()))
                    if self.blocks.qsize() < LIVE_BURST_BLOCKS - 1:
                        self.stopping.wait(max(0, arrival + LIVE_PULSE_PREROLL_S - time.monotonic()))
                elif not self.live:
                    self.stopping.wait(max(0.0, self.next_send - time.monotonic()))
                if self.stopping.is_set():
                    self.dropped += len(block) // 2
                    break
                now = time.monotonic()
                if now < retry_after or (self.live and now - arrival > self.queue_limit):
                    self.dropped += len(block) // 2
                    continue
                if self.live:
                    buffered = self.sent > 0 and (self.playback_buffer_ms or 0) >= LIVE_BLOCK_S * 1000
                    if self.blocks.skip_pause(block, arrival, now, buffered):
                        continue
                idle = now
                try:
                    self._write(block, arrival, now)
                except OSError as exc:
                    if not self.stopping.is_set():
                        self.error = f"Playback output connection or write failed: {exc}"
                    self.dropped += len(block) // 2
                    self._disconnect()
                    retry_after = time.monotonic() + 1.0
        except Exception as exc:
            self.error = f"Playback thread stopped: {exc}"
            logging.exception("PCM output stopped")
        finally:
            self._disconnect()
            with self.input_lock:
                self.writer_active = False
                if self.resume_pending:
                    self._resume_locked()


class SpeakerCard:
    PREFIX = "speaker"

    def __init__(self, ros, link, config, *, mic_server="", mic_topic=None):
        self.ros = ros
        topics = config.get("live_topics", DEFAULT_LIVE_TOPICS)
        if isinstance(topics, str):
            topics = [topics]
        if not isinstance(topics, (list, tuple)) or not all(isinstance(t, str) and t.startswith("/") for t in topics):
            logging.warning("Invalid speaker.live_topics. Using the default microphone topics.")
            topics = DEFAULT_LIVE_TOPICS
        self.live_topics = set(topics)
        if mic_topic:
            self.live_topics.add(mic_topic)
        self.configured_host = (os.environ.get("Q1_SPEAKER_HOST") or config.get("host") or "").strip()
        self.port = int(config.get("port", 6001))
        self.timeout = float(config.get("timeout_s", 2))
        self.pulse_sink = (os.environ.get("Q1_PULSE_PLAYBACK_SINK") or config.get("pulse_sink") or "").strip()
        self.pulse_server = (os.environ.get("Q1_SPEAKER_PULSE_SERVER") or config.get("pulse_server")
                             or os.environ.get("PULSE_SERVER") or mic_server or "").strip()
        self._volume = RobotVolume(link, VOLUME_REQUEST_TIMEOUT_S,
                                   pulse_sink=self.pulse_sink, pulse_server=self.pulse_server)
        self.starting = None
        self.lock = Lock()
        self.node = self.stream = self.topic = None
        self.speech_traces = set()

    @property
    def volume(self) -> RobotVolume:
        """Shared with native TTS so both cards serialize access to the same backend."""
        return self._volume

    def pause_for_speech(self, trace):
        with self.lock:
            self.starting = None
            if not self.speech_traces and self.stream is not None:
                self.stream.pause()
            self.speech_traces.add(trace)

    def finish_speech(self, trace):
        with self.lock:
            if trace not in self.speech_traces:
                return
            self.speech_traces.remove(trace)
            if not self.speech_traces and self.stream is not None:
                self.stream.resume()

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "Subscribe to the connected PCM-16k audio stream"),
            "stop": ([], "Stop receiving audio and clear the playback queue"),
            "info": ([], "View playback status"),
            "get_volume": ([], "Read the speaker volume"),
            "set_volume": (["volume"], "Set the speaker volume"),
        }, {
            "input_topic": {"type": "string"},
            "volume": {"type": "integer", "minimum": 0, "maximum": 100},
        })
        schema["x-resource"] = "mouth"
        schema["x-action-params"]["set_volume"]["required"] = ["volume"]
        return tool(self.PREFIX, "actuator", "PrimeBot Q1 speaker: play PCM-16k audio and control the volume",
                    schema, topic_in=[AUDIO_INPUT])

    def start(self):
        # The driver starts independently of the canvas. Attach only on canvas start.
        pass

    def stop(self):
        with self.lock:
            self._detach()

    def _detach(self):
        self.starting = None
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

            wired = wired_endpoint(robot_ip, log_route=False)
        except (OSError, RuntimeError, ValueError) as exc:
            raise OSError(f"Q1 wired speaker connection is unavailable: {exc}") from exc
        if wired:
            return (robot_ip, self.port), (wired[1], 0)
        return ("127.0.0.1", self.port), None

    def _open_output(self, live):
        if self.pulse_sink:
            from pulse_playback import PulsePlayback

            return PulsePlayback(self.pulse_sink, self.timeout, server=self.pulse_server, live=live)
        target, source_address = self._tcp_endpoint()
        # Only the default direct link may use the Q1 native audio service.
        # Explicit host/port overrides must not silently route to another device.
        native = source_address and self.port == 6001 and not self.configured_host
        remaining = min(self.timeout, 2.0)
        deadline = time.monotonic() + remaining
        try:
            while True:
                try:
                    output = socket.create_connection(target, remaining, source_address=source_address)
                    break
                except ConnectionRefusedError:
                    if not native:
                        raise
                    from pulse_playback import PulsePlayback

                    server = f"tcp:{target[0]}:4713"
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise
                    try:
                        return PulsePlayback(Q1_BUILTIN_SINK, remaining, server=server, live=live)
                    except OSError as exc:
                        if deadline - time.monotonic() <= 0.15:
                            raise OSError(f"TCP refused and PulseAudio at {server} failed: {exc}") from exc
                    time.sleep(0.15)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise
        except OSError as exc:
            raise OSError(f"Q1 speaker connection to {target[0]}:{target[1]} failed: {str(exc) or type(exc).__name__}. "
                          "Check the wired link and the Q1 audio service.") from exc
        try:
            # Bound stale connections when the board loses power without a FIN.
            if source_address and hasattr(socket, "TCP_USER_TIMEOUT"):
                output.setsockopt(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, 2000)
            output.settimeout(self.timeout)
            return output
        except OSError:
            output.close()
            raise

    def _attach(self, topic):
        from audio_msgs.msg import AudioChunk
        from rclpy.exceptions import InvalidTopicNameException
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.validate_full_topic_name import validate_full_topic_name

        if not isinstance(topic, str) or not topic.startswith("/"):
            raise SpeakerError("Connect a PCM-16k input topic to the speaker")
        try:
            validate_full_topic_name(topic)
        except InvalidTopicNameException as exc:
            raise SpeakerError("Invalid PCM-16k input topic") from exc
        live = topic in self.live_topics
        with self.lock:
            if self.speech_traces:
                raise SpeakerError("Q1 is playing speech. Start the speaker after speech playback ends")
            if self.starting is not None:
                raise SpeakerError("Q1 speaker startup is already in progress")
            if (topic == self.topic and live == self.stream.live and self.stream.thread.is_alive()
                    and not self.stream.error):
                return {**self._info(), "state": "ready"}
            self._detach()
            self.starting = attempt = object()
        # Stop and native speech can cancel a pending board connection.
        try:
            stream = Stream(lambda: self._open_output(live), live=live,
                            connect_tcp=not bool(self.pulse_sink),
                            open_immediately=live and bool(self.pulse_sink))
        except Exception:
            with self.lock:
                if self.starting is attempt:
                    self.starting = None
            raise
        with self.lock:
            if self.starting is not attempt:
                stream.close()
                raise SpeakerError("Q1 speaker startup was cancelled")
            self.starting = None
            self.stream = stream
            try:
                self.node = Node("primebot_q1_speaker", context=self.ros.ctx_core,
                                 start_parameter_services=False)
                # Allow one DDS message per queued block, including paced playback's EOF slot.
                # Sources can batch blocks, so depth is a message limit, not a time guarantee.
                qos = QoSProfile(depth=stream.blocks.maxsize, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.node.create_subscription(AudioChunk, topic, stream.offer, qos)
                self.ros.executor_core.add_node(self.node)
                self.topic = topic
                return {**self._info(), "state": "ready"}
            except Exception:
                self._detach()
                raise

    def _info(self):
        stream = self.stream
        live = stream.blocks if stream and stream.live else None
        if stream is None:
            state = "idle"  # Stopping detaches PCM even while native speech still owns the output.
        elif self.speech_traces:
            state = "paused"
        else:
            state = "running" if stream.thread.is_alive() and not stream.error else "error"
        return {
            "state": state,
            "live": bool(stream and stream.live),
            "topic_in": [{**AUDIO_INPUT, "topic": self.topic}] if self.topic else [],
            "output_sample_rate_hz": OUTPUT_RATE,
            "input_samples": stream.received if stream else 0,
            "output_samples": stream.sent if stream else 0,
            "dropped_input_samples": stream.dropped if stream else 0,
            "skipped_quiet_samples": live.skipped_quiet if live else 0,
            "trimmed_samples": live.trimmed if live else 0,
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
        if action in ("set_volume", "get_volume"):
            result = self.volume.call(action, args)
            if result["ret"]:
                # The shared firmware link can return localized diagnostics.
                message = result.get("message")
                if not isinstance(message, str) or not message or not message.isascii():
                    code = result.get("error") or "volume_error"
                    message = f"Q1 volume request failed ({code})."
                    if result.get("execution_uncertain"):
                        message += " Read the current volume before retrying."
                return {**result, "state": "error", "message": message}
            return {**result, "state": "ready"}
        try:
            if action == "start":
                return self._attach(args.get("input_topic"))
            with self.lock:
                if action == "stop":
                    self._detach()
                elif action not in ("info", self.PREFIX):
                    return None
                return self._info()
        except (SpeakerError, ValueError, RuntimeError, ImportError, OSError) as error:
            return {"state": "error", "error": str(error)}
