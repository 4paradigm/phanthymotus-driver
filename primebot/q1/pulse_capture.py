"""Shared PulseAudio process and aligned PCM reader for Q1 microphone cards."""
import os
import time
from subprocess import PIPE, Popen, TimeoutExpired
from threading import Thread

SAMPLE_RATE = 16_000
CHANNELS = 8
PULSE_SOURCE = "alsa_input.platform-aw89403_sound.pro-input-0"
START_TIMEOUT_S = 4.0
STALL_TIMEOUT_S = 3.0

def resolve_endpoint(config):
    return (os.environ.get("Q1_MIC_PULSE_SERVER") or config.get("pulse_server") or "",
            os.environ.get("Q1_MIC_SOURCE") or config.get("source") or PULSE_SOURCE)

def start_parec(pulse_server, source):
    return Popen(["parec", "--raw", "--format=s16le", f"--rate={SAMPLE_RATE}",
                  f"--channels={CHANNELS}", f"--device={source}",
                  "--channel-map=" + ",".join(f"aux{i}" for i in range(CHANNELS)),
                  "--latency-msec=32"], stdout=PIPE, bufsize=0,
                 env={**os.environ, "PULSE_SERVER": pulse_server})

def stop_process(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except TimeoutExpired:
            process.kill()
            process.wait(timeout=1)

class PulseCapture:
    """Own one parec reader; deliver each aligned PCM chunk to ``on_chunk``."""
    def __init__(self, process, chunk_bytes, on_chunk, on_end, *, name, clock=time.monotonic):
        self.process = process
        self.chunk_bytes = chunk_bytes
        self.on_chunk = on_chunk
        self.on_end = on_end
        self.clock = clock
        self.chunks = 0
        self.last_chunk_at = None
        self.error = ""
        self.thread = Thread(target=self._read, daemon=True, name=name)

    def start(self):
        self.thread.start()

    def stop(self):
        stop_process(self.process)

    def _read(self):
        pending = bytearray()
        error = "Q1 PulseAudio capture ended; check the server and microphone source"
        try:
            with self.process.stdout as stream:
                while data := stream.read(self.chunk_bytes - len(pending)):
                    pending.extend(data)
                    if len(pending) < self.chunk_bytes:
                        continue
                    chunk = bytes(pending)
                    pending.clear()
                    self.chunks += 1
                    self.last_chunk_at = self.clock()
                    self.on_chunk(chunk, round(time.time_ns() / 1_000), self)
        except Exception as exc:
            error = f"Q1 microphone stream failed: {exc}"
        finally:
            self.error = error
            self.on_end(error, self)
