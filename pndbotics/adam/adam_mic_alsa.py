"""Linux ALSA discovery and ffmpeg arguments, without ROS dependencies."""

from pathlib import Path
import re


OUTPUT_RATE = 16000
FRAME_BYTES = 1024  # 32 ms of mono 16 kHz S16LE.
_CAPTURE_PCM = re.compile(r"pcmC(\d+)D(\d+)c")


def usb_capture_devices(sound_class=Path("/sys/class/sound")):
    """Return ALSA addresses for endpoints with capture capability on the USB bus."""
    devices = []
    for pcm in sound_class.glob("pcmC*D*c"):
        match = _CAPTURE_PCM.fullmatch(pcm.name)
        if not match:
            continue
        card, device = match.groups()
        subsystem = sound_class / f"card{card}" / "device" / "subsystem"
        if subsystem.is_symlink() and subsystem.resolve().name == "usb":
            devices.append(f"plughw:CARD={card},DEV={device}")
    return sorted(devices)


def build_ffmpeg_command(device, *, input_rate=48000, input_channels=2,
                         channel=0):
    """Capture from ALSA and convert the selected channel to mono 16 kHz S16LE."""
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
