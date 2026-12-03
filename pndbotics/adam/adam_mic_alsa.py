"""ALSA/ffmpeg helpers for the Adam microphone card.

Kept free of ROS imports so device discovery and the capture command can be
unit-tested without a robot, a sound card, or rclpy.

Discovery deliberately does not require ``alsa-utils``: the image ships
``ffmpeg`` (which pulls libasound) but not ``arecord``, so when ``arecord`` is
absent the card falls back to parsing ``/proc/asound/cards``.
"""

import re
import subprocess

# Perception expects 16 kHz mono S16LE.
OUTPUT_RATE = 16000
# 1024 bytes = 32 ms of mono 16 kHz S16LE.
FRAME_BYTES = 1024

# Example: "card 3: DJI [DJI Mic Mini 2], device 0: USB Audio [USB Audio]"
_CARD_LINE = re.compile(
    r"^card\s+(\d+):\s+(\S+)\s+\[([^\]]*)\],\s+device\s+(\d+):",
    re.MULTILINE,
)

# Example: " 3 [DJI            ]: USB-Audio - DJI Mic Mini 2"
_PROC_CARD_LINE = re.compile(r"^\s*(\d+)\s+\[([^\]\s]+)\s*\]:\s*(.*)$",
                             re.MULTILINE)


def _matches(needle, *parts):
    joined = " ".join(part for part in parts if part).lower()
    return needle in joined


def _detect_from_arecord(match, arecord, timeout):
    try:
        completed = subprocess.run(
            [arecord, "-l"], capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return None

    needle = (match or "").strip().lower()
    for line in (completed.stdout or "").splitlines():
        found = _CARD_LINE.match(line.strip())
        if not found:
            continue
        card_id, card_name, device = (found.group(2), found.group(3),
                                      found.group(4))
        if needle and not _matches(needle, card_id, card_name):
            continue
        # plughw lets ALSA convert the receiver's native 48 kHz stereo to the
        # 16 kHz mono stream perception wants, without pinning the device.
        return f"plughw:CARD={card_id},DEV={device}"
    return None


def _detect_from_proc(match, path="/proc/asound/cards"):
    try:
        with open(path, encoding="utf-8", errors="replace") as handle:
            text = handle.read()
    except OSError:
        return None

    needle = (match or "").strip().lower()
    for found in _PROC_CARD_LINE.finditer(text):
        card_id, description = found.group(2), found.group(3)
        if needle and not _matches(needle, card_id, description):
            continue
        return f"plughw:CARD={card_id},DEV=0"
    return None


def detect_capture_device(match="dji", *, arecord="arecord", timeout=5.0,
                          proc_cards="/proc/asound/cards"):
    """Return an ALSA ``plughw:`` name for the first matching capture card.

    ``match`` is compared case-insensitively against the card id and the card
    name/description, so ``"dji"`` finds ``card 3: DJI [DJI Mic Mini 2]``.
    Tries ``arecord -l`` first and falls back to ``/proc/asound/cards`` when
    ``arecord`` is not installed.  Returns None when nothing matches; the
    caller reports that as a card error instead of raising.
    """
    device = _detect_from_arecord(match, arecord, timeout)
    if device is None:
        device = _detect_from_proc(match, proc_cards)
    return device


def build_ffmpeg_command(device, *, input_rate=48000, input_channels=2,
                         channel=0):
    """Build the ffmpeg command that converts a capture device to PCM-16k.

    ``input_rate``/``input_channels`` describe what the receiver advertises
    (the DJI receiver is 48 kHz stereo); ``channel`` selects which input
    channel is kept when more than one arrives.  Output is always mono
    16 kHz S16LE on stdout.
    """
    filters = [f"aresample={OUTPUT_RATE}"]
    if input_channels > 1:
        filters.append(f"pan=mono|c0=c{int(channel)}")
    return [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
        "-f", "alsa",
        "-ar", str(int(input_rate)),
        "-ac", str(int(input_channels)),
        "-i", device,
        "-af", ",".join(filters),
        "-ac", "1",
        "-ar", str(OUTPUT_RATE),
        "-flush_packets", "1",
        "-f", "s16le",
        "pipe:1",
    ]
