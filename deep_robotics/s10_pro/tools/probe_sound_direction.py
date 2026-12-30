"""Inspect ALSA without recording. Use --record only with consent on the audio host.

Without arguments, report the kernel's PCM status and USB stream descriptors.
--record writes a new private WAV. --analyze runs offline and requires NumPy.
"""

import argparse
import itertools
import json
import os
import re
import subprocess
import wave
from pathlib import Path

ASOUND = Path("/proc/asound")
RATE = 16000
WINDOW = 1024
MAX_LAG = 24  # Same +/- 1.5 ms search as BUMI at 16 kHz.


def inspect_audio():
    report = {}
    for pattern in ("cards", "pcm", "card[0-9]*/stream*", "card[0-9]*/pcm*c/sub*/status",
                    "card[0-9]*/pcm*c/sub*/hw_params"):
        for path in sorted(ASOUND.glob(pattern)):
            try:
                report[str(path)] = path.read_text(errors="replace").strip()
            except OSError as exc:
                report[str(path)] = str(exc)
    for cmd in (["arecord", "-l"], ["systemctl", "is-active", "audio_node.service"]):
        try:
            result = subprocess.run(cmd, check=False, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, timeout=5, text=True, errors="replace")
            report[" ".join(cmd)] = {"exit": result.returncode, "output": result.stdout.strip()}
        except (OSError, subprocess.TimeoutExpired) as exc:
            report[" ".join(cmd)] = {"error": str(exc)}
    return report


def record(path, device, channels, seconds):
    # Avoid plughw, which can silently expand mono/stereo into extra channels.
    match = re.fullmatch(r"hw:(?:CARD=)?([A-Za-z0-9_-]+),(?:DEV=)?([0-9]+)", device)
    if not match or not 2 <= channels <= 16 or not 1 <= seconds <= 10:
        raise ValueError("Require hw:<card>,<device>, 2-16 channels and 1-10 seconds")
    if path.exists():
        raise FileExistsError(f"Refusing to overwrite {path}")
    card, dev = match.groups()
    card_dir = ASOUND / (f"card{card}" if card.isdigit() else card)
    subs = list((card_dir / f"pcm{dev}c").glob("sub[0-9]*"))
    if not subs or any((p / "status").read_text().strip() != "closed" for p in subs):
        raise ValueError(f"{device} busy or idle state unknown; no recording started")

    cmd = ["arecord", "--nonblock", "--fatal-errors", "-D", device, "-t", "raw",
           "-f", "S16_LE", "-r", str(RATE), "-c", str(channels), "-d", str(seconds)]
    result = subprocess.run(cmd, check=False, capture_output=True, timeout=seconds + 5)
    # arecord may negotiate a *nearby* rate. With -d the byte count follows
    # the actual rate, so never label a mismatched or partial capture 16 kHz.
    if result.returncode or len(result.stdout) != RATE * channels * seconds * 2:
        raise ValueError("Failed or unexpected capture size: "
                         + result.stderr.decode(errors="replace"))
    flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_BINARY", 0)
    with os.fdopen(os.open(path, flags, 0o600), "wb") as stream, wave.open(stream, "wb") as wav:
        wav.setparams((channels, 2, RATE, 0, "NONE", ""))
        wav.writeframes(result.stdout)
    return {"wav": str(path), "device": device, "channels": channels,
            "rate": RATE, "seconds": seconds}


def analyze(path):
    import numpy as np

    with wave.open(str(path), "rb") as wav:
        channels, width, rate, frames = wav.getparams()[:4]
        if not (2 <= channels <= 16 and width == 2 and rate == RATE
                and WINDOW <= frames <= 10 * RATE):
            raise ValueError("Expected 2-16 channels, 16 kHz PCM16, 64 ms to 10 seconds")
        raw = wav.readframes(frames)
        if len(raw) != frames * channels * 2:
            raise ValueError("Truncated WAV")

    samples = np.frombuffer(raw, dtype="<i2").reshape(-1, channels).astype(float)
    rms = samples.std(axis=0)
    levels = [{"channel": i + 1, "rms_ac": round(float(level), 2),
               "peak": int(np.abs(samples[:, i]).max()), "quiet": bool(level < 10)}
              for i, level in enumerate(rms)]
    blocks = samples[:frames // WINDOW * WINDOW].reshape(-1, WINDOW, channels)
    centered = blocks - blocks.mean(axis=1, keepdims=True)
    active = blocks.std(axis=1) >= 10
    window = np.hanning(WINDOW)
    fft = np.fft.rfft(centered * window[None, :, None], n=2 * WINDOW, axis=1)
    # PHAT gives a weak bin the same weight as speech. Exclude fan tones,
    # quiet passbands and spectral leakage before normalizing the cross-power.
    freq = np.fft.rfftfreq(2 * WINDOW, 1 / RATE)
    fft[:, (freq < 300) | (freq > 5500)] = 0
    mag = np.abs(fft)
    band_rms = np.sqrt(np.sum(mag ** 2, axis=1) / (WINDOW * np.sum(window ** 2)))
    fft[mag <= mag.max(axis=1, keepdims=True) * 0.01] = 0
    fft *= (band_rms >= 10)[:, None, :]
    offsets = np.arange(-MAX_LAG, MAX_LAG + 1)
    pairs = []
    for i, j in itertools.combinations(range(channels), 2):
        a, b = samples[:, i], samples[:, j]
        usable = active[:, i] & active[:, j]
        corr = float(np.corrcoef(a, b)[0, 1]) if rms[i] and rms[j] else None
        duplicate = corr is not None and abs(corr) >= 0.9999
        # Positive lag means j arrives later than i. Report frame support and
        # dispersion; never interpret a zero-energy or copied track as a delay.
        lags = []
        negative = 0
        if not duplicate and usable.any():
            cross = fft[usable, :, j] * fft[usable, :, i].conj()
            gcc = np.fft.irfft(cross / np.maximum(np.abs(cross), 1e-12), axis=1)
            local = gcc[:, offsets]
            # An inverted channel produces a negative main peak. Its sign
            # describes polarity, not which microphone heard the sound first.
            magnitude = np.abs(local)
            peaks = np.argmax(magnitude, axis=1)
            main = magnitude.max(axis=1)
            outside = np.abs(offsets - offsets[peaks, None]) > 2
            rival = np.max(magnitude * outside, axis=1)
            strong = ((main >= 0.12) & (rival <= 0.8 * main)
                      & (peaks > 0) & (peaks < 2 * MAX_LAG))
            # Same three-point interpolation as BUMI for sub-sample delays.
            k = peaks[strong]
            sign = np.sign(local[strong, k])
            negative = int(np.sum(sign < 0))
            left, middle, right = (sign * local[strong, k + offset] for offset in (-1, 0, 1))
            curvature = np.maximum(2 * middle - left - right, 1e-12)
            lags = k - MAX_LAG + 0.5 * (right - left) / curvature
        pairs.append({"pair": [i + 1, j + 1], "identical": bool(np.array_equal(a, b)),
                      "possible_copy": duplicate, "correlation": corr,
                      "active_windows": int(usable.sum()), "strong_windows": len(lags),
                      "negative_peak_windows": negative,
                      "median_lag_samples": round(float(np.median(lags)), 3) if len(lags) else None,
                      "lag_std_samples": round(float(np.std(lags)), 3) if len(lags) else None})
    return {"wav": str(path), "rate": rate, "frames": frames, "channels": levels, "pairs": pairs,
            "note": "Positive lag means second channel later. Compare multiple directions. "
                    "These statistics cannot prove synchronization, independence or geometry."}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--record", type=Path, metavar="NEW.wav")
    mode.add_argument("--analyze", type=Path, metavar="FILE.wav")
    parser.add_argument("--device", help="Native capture PCM, e.g. hw:1,0 or hw:CARD=Speaker,DEV=0")
    parser.add_argument("--channels", type=int, help="Native capture channels from USB descriptor")
    parser.add_argument("--seconds", type=int, default=4)
    args = parser.parse_args(argv)
    try:
        if args.record:
            if not args.device or not args.channels:
                parser.error("--record requires explicit --device and --channels")
            report = record(args.record, args.device, args.channels, args.seconds)
        elif args.analyze:
            report = analyze(args.analyze)
        else:
            report = inspect_audio()
    except (OSError, ImportError, EOFError, wave.Error, ValueError, subprocess.TimeoutExpired) as exc:
        print(json.dumps({"error": str(exc) or type(exc).__name__}))
        return 1
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
