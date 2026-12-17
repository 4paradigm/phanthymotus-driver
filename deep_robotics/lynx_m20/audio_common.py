"""M20 optional local ALSA backend; never selects an unverified device."""
import re
import subprocess

FORMAT = "audio/pcm-16k"
MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
FRAME_BYTES = 640  # 20 ms, mono, signed 16-bit little endian, 16 kHz
CAPTURE_BYTES = 2 * FRAME_BYTES  # Core ASR needs at least 512 samples per chunk.
EOF = bytes.fromhex("0100ffff0100ffff")

def command(program, device):
    if program not in ("arecord", "aplay"):
        raise ValueError("unsupported audio program")
    if not isinstance(device, str) or not re.fullmatch(r"[A-Za-z0-9_:=,.-]{1,128}", device):
        raise ValueError("explicit ALSA device required")
    return [program, "-q", "-D", device, "-t", "raw", "-f", "S16_LE", "-r", "16000", "-c", "1"]

def close_process(process):
    if process is None: return
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=1)
    for stream in (process.stdin, process.stdout):
        if stream is not None: stream.close()
