"""Isolated CPU worker. Reads Q1 JPEGs and the unmodified eight-channel microphone."""
import json
import math
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from collections import deque

from speaker_fusion import Face, SpeakerFusion

HEADER = struct.Struct("!dI")
AUDIO_BYTES = 320 * 8 * 2  # 20 ms, 16 kHz S16LE, 8 channels


def read_exact(stream, size):
    """从管道完整读取指定字节数，避免短读导致音频/视频流误判断开。"""
    buf = bytearray()
    while len(buf) < size:
        chunk = stream.read(size - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


class AudioWindow:
    def __init__(self):
        self.frames = deque(maxlen=32)
        self.lock = threading.Lock()

    def append(self, stamp, voice, playback):
        with self.lock:
            self.frames.append((stamp, voice, playback))

    def at(self, stamp, now):
        with self.lock:
            samples = list(self.frames)
        if not samples or not 0 <= now - samples[-1][0] <= .11:
            return "audio_stale"
        if any(loop for t, _, loop in samples if 0 <= now - t <= .3):
            return "playback"
        paired = [(t, voice) for t, voice, _ in samples if abs(stamp - t) <= .10]
        if len(paired) < 3 or paired[-1][0] - paired[0][0] < .035:
            return "unpaired"
        recent = [v for t, v, _ in samples if 0 <= now - t <= .08]
        if sum(v for _, v in paired) >= len(paired) * .6 and sum(recent) >= 2:
            return "speech"
        return "quiet"


def classify(raw, vad):
    import numpy as np

    # The first two channels carry Q1 playback. The SDK records channels
    # 5 and 6 at 10x gain. Do not infer direction from uncalibrated geometry.
    channels = np.frombuffer(raw, dtype="<i2").reshape(320, 8).astype(np.float32)
    playback = np.mean(channels[:, :2] ** 2) >= 50 ** 2
    pcm = np.clip(5 * (channels[:, 4] + channels[:, 5]), -32768, 32767)
    speech = vad.is_speech(pcm.astype("<i2").tobytes(), 16000)
    return bool(speech and np.mean(pcm ** 2) >= 120 ** 2), bool(playback)


def listen(stream, window, vad):
    while True:
        raw = read_exact(stream, AUDIO_BYTES)
        if raw is None:
            return
        window.append(time.monotonic(), *classify(raw, vad))


def detect(jpeg, mesh):
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("invalid JPEG")
    h, w = image.shape[:2]
    result = mesh.process(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
    faces = []
    for landmarks in result.multi_face_landmarks or []:
        points = landmarks.landmark

        def distance(a, b):
            return math.hypot((points[a].x - points[b].x) * w, (points[a].y - points[b].y) * h)

        eyes = distance(33, 263)
        x = (points[33].x + points[263].x) / 2
        y = (points[33].y + points[263].y) / 2
        if eyes < 24 or not (0 < x < 1 and 0 < y < 1 and 0 < points[13].y < 1 and 0 < points[14].y < 1):
            continue
        gap = distance(13, 14) / eyes
        if math.isfinite(gap) and 0 <= gap <= .65:
            faces.append(Face(x, y, eyes / w, gap))
    return faces


def main():
    import mediapipe as mp
    import webrtcvad

    # 收到 SIGTERM 时通过 SystemExit 进入 finally，确保优雅停止 parec 进程。
    def _on_term(_signum, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, _on_term)

    window = AudioWindow()
    fusion = SpeakerFusion()
    command = ["parec", "--raw", "--format=s16le", "--rate=16000", "--channels=8",
               "--device=" + os.environ["Q1_MIC_SOURCE"], "--latency-msec=20",
               "--channel-map=" + ",".join(f"aux{i}" for i in range(8))]
    with mp.solutions.face_mesh.FaceMesh(static_image_mode=True, max_num_faces=5,
                                         min_detection_confidence=.6) as mesh:
        proc = subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0)
        try:
            reader = threading.Thread(target=listen, args=(proc.stdout, window, webrtcvad.Vad(2)),
                                      daemon=True)
            reader.start()
            print("ready", flush=True)
            while (header := read_exact(sys.stdin.buffer, HEADER.size)) is not None:
                stamp, length = HEADER.unpack(header)
                if not 0 < length <= 4 * 1024 * 1024:
                    raise ValueError("JPEG length")
                jpeg = read_exact(sys.stdin.buffer, length)
                if jpeg is None:
                    break
                if not reader.is_alive():
                    raise RuntimeError("Q1 audio stream ended")
                faces = detect(jpeg, mesh)
                now = time.monotonic()
                audio = window.at(stamp, now)
                if not 0 <= now - stamp < .25:
                    audio = "video_stale"
                result = fusion.update(stamp, faces, audio)
                print(json.dumps(dict(result, audio=audio, faces=len(faces)), allow_nan=False),
                      flush=True)
        finally:
            if proc.poll() is None:
                proc.terminate()
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            reader.join(timeout=1)
            try:
                proc.stdout.close()
            except OSError:
                pass


if __name__ == "__main__":
    main()
