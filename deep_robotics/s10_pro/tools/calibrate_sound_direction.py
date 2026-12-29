"""Offline S10 calibration from four labelled native PCM16 recordings.

Record at least 0.5 s of background, then a single source speaking for
several seconds. Keep the unit still. No device access or deployment.
"""

import argparse
import json
import sys
import wave
from pathlib import Path

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sound_direction import (
        RATE,
        WINDOW,
        ActivityGate,
        channel_indices,
        estimate_angle,
        estimate_signature,
        pool_signatures,
        validate_calibration,
    )
else:
    from ..sound_direction import (
        RATE,
        WINDOW,
        ActivityGate,
        channel_indices,
        estimate_angle,
        estimate_signature,
        pool_signatures,
        validate_calibration,
    )

AXES = {"front": 0, "right": -90, "back": 180, "left": 90}


def signatures(path, mapping):
    with wave.open(str(path), "rb") as wav:
        channels, width, rate, frames = wav.getparams()[:4]
        indices = channel_indices(mapping, channels)
        if width != 2 or rate != RATE or not RATE <= frames <= RATE * 10:
            raise ValueError(f"{path}: expected 1-10 seconds of native PCM16 at 16 kHz")
        raw = wav.readframes(frames)
        if len(raw) != frames * channels * 2:
            raise ValueError(f"{path}: incomplete recording")
    audio = np.frombuffer(raw, dtype="<i2").reshape(frames, channels)[:, indices]
    gate = ActivityGate()
    accepted = []
    active = 0
    flags = []
    for start in range(0, frames - WINDOW + 1, WINDOW):
        block = audio[start:start + WINDOW]
        flags.append(gate.accepts(block))
        if flags[-1]:
            active += 1
            signature = estimate_signature(block)
            if signature is not None:
                accepted.append(signature)
    if len(indices) == 3 and len(accepted) < max(6, 0.5 * active):
        # Keep groups independent. Require the same activation and
        # three-edge consistency as the live estimator's longer window.
        groups = []
        eligible = 0
        for i in range(0, len(flags) - 2, 3):
            if sum(flags[i:i+3]) >= 2:
                eligible += 1
                sig = pool_signatures(audio[i*WINDOW:(i+3)*WINDOW])
                if sig is not None:
                    groups.append(sig)
        if len(groups) >= max(3, .5 * eligible):
            return channels, np.array(groups)
    if len(accepted) < max(6, 0.5 * active):
        raise ValueError(f"{path}: insufficient consistent signal ({len(accepted)}/{active} active blocks)")
    return channels, np.array(accepted)


def calibrate(paths, device, mapping):
    measurements = {}
    channels = None
    for name in AXES:
        count, delays = signatures(paths[name], mapping)
        if channels is not None and channels != count:
            raise ValueError("Channel counts differ between recordings")
        channels = count
        measurements[name] = delays
    data = {"device": device, "channels": channels, "sample_rate": RATE, "mic_channels": mapping}
    for name in ("front", "right"):
        data[name] = np.median(measurements[name], axis=0).tolist()
    _, basis = validate_calibration(data, device, channels)
    # Reject an inconsistent take or a linear array. Back and left are not
    # used to fit the axes; verify their polarity before writing any file.
    for name, target in AXES.items():
        angles = [estimate_angle(item, basis) for item in measurements[name]]
        hits = sum(a is not None and abs((a - target + 180) % 360 - 180) <= 25 for a in angles)
        if hits < 0.75 * len(angles):
            raise ValueError(f"{name}: only {hits}/{len(angles)} reliable blocks within 25 degrees")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in AXES:
        parser.add_argument(f"--{name}", required=True, type=Path)
    parser.add_argument("--device", required=True, help="Exact native hw: device used for capture")
    parser.add_argument("--mic-channels", type=int, nargs="+", required=True,
                        help="Three or four verified microphone numbers, one-based, in fixed order")
    parser.add_argument("--output", type=Path, required=True, help="New local JSON path")
    args = parser.parse_args()
    try:
        result = calibrate(vars(args), args.device, args.mic_channels)
        with args.output.open("x", encoding="utf-8") as out:
            print(json.dumps(result, indent=2, allow_nan=False), file=out)
    except (ValueError, EOFError, OSError, wave.Error) as exc:
        parser.error(str(exc))
    print(f"Saved {args.output}. Validate on separate recordings before deployment.")


if __name__ == "__main__":
    main()
