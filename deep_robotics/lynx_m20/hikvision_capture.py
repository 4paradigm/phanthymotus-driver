"""HIKMICRO microphone input and G.711 mu-law decoding."""

import struct

from deep_robotics.lynx_m20.audio_common import AudioDeviceError, WIRE_BYTES
from deep_robotics.lynx_m20.hikvision_audio import CHANNEL, mode_fields


def capture_profile(original, capabilities):
    return mode_fields(original, capabilities, "audioInputType", "MicIn")


def _decode(value):
    value = (~value) & 255
    sample = (((value & 15) << 3) + 132) << ((value & 112) >> 4)
    return 132 - sample if value & 128 else sample - 132


def ulaw_to_pcm(data):
    if len(data) != WIRE_BYTES:
        raise ValueError("expected 20 ms G.711 frame")
    samples = [_decode(v) for v in data]
    # Linear interpolation; the final sample is held at the frame boundary.
    output = []
    for i, value in enumerate(samples):
        following = samples[min(i+1, len(samples)-1)]
        output.extend((value, (value + following) // 2))
    return struct.pack("<320h", *output)


def capture(emit, transport, stop, progress):
    with transport.session() as session:
        with transport.request(session, "GET", CHANNEL + "/audioData", stream=True) as response:
            content = response.headers.get("Content-Type", "").lower()
            if response.status_code != 200 or not content.startswith(("audio/", "application/octet-stream")):
                raise AudioDeviceError("audio input rejected")
            buffer = bytearray()
            for chunk in response.iter_content(chunk_size=WIRE_BYTES):
                if stop.is_set():
                    return
                buffer.extend(chunk)
                while len(buffer) >= WIRE_BYTES and not stop.is_set():
                    emit(ulaw_to_pcm(buffer[:WIRE_BYTES]))
                    del buffer[:WIRE_BYTES]
                    progress()
