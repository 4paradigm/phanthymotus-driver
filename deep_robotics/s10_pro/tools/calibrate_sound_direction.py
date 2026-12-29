"""Offline S10 calibration from four labelled native PCM16 recordings.

Record one second of background, then a single source speaking for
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
        validate_sector_calibration,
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
        validate_sector_calibration,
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


def calibrate(paths, device, mapping, *, four_sectors=False, spatial_whitening=False):
    if spatial_whitening and not four_sectors:
        raise ValueError("Spatial whitening requires --four-sectors")
    if four_sectors and len(mapping) != 3:
        raise ValueError("Four-sector calibration requires three selected microphones")
    measurements = {}
    channels = None
    for name in AXES:
        count, delays = signatures(paths[name], mapping)
        if channels is not None and channels != count:
            raise ValueError("Channel counts differ between recordings")
        channels = count
        measurements[name] = delays
    data = {"device": device, "channels": channels, "sample_rate": RATE, "mic_channels": mapping}
    if four_sectors:
        data.update(mode="four_sectors", templates={})
        if spatial_whitening:
            data["spatial_whitening"] = True
        for name, delays in measurements.items():
            center = np.median(delays, axis=0)
            # Check repeatability on all pairs, including the derived edge.
            errors = delays - center
            edges = np.column_stack((errors, errors[:, 1] - errors[:, 0]))
            if np.mean(np.abs(edges).max(axis=1) <= .5) < .75:
                raise ValueError(f"{name}: inconsistent sector measurements")
            data["templates"][name] = center.tolist()
        indices, detector = validate_sector_calibration(data, device, channels)
        # GCC also finds inverted peaks. Replay the actual classifier so a
        # polarity mismatch or an unusable floor cannot silently calibrate.
        for name in AXES:
            detector.reset()
            with wave.open(str(paths[name]), "rb") as wav:
                if (wav.getsampwidth(), wav.getnchannels(), wav.getframerate()) != (2, channels, RATE):
                    raise ValueError(f"{name}: recording format changed")
                labels = set()
                for _ in range(wav.getnframes() // WINDOW):
                    block = np.frombuffer(wav.readframes(WINDOW), dtype="<i2").reshape(WINDOW, channels)
                    decision = detector.push(block[:, indices])
                    if decision is not None:
                        labels.add(decision[0])
            if labels != {name}:
                raise ValueError(f"{name}: sector classifier did not confirm the expected direction")
        return data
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
    parser.add_argument("--four-sectors", action="store_true",
                        help="Fit four measured sector centers for three selected microphones")
    parser.add_argument("--spatial-whitening", action="store_true",
                        help="Use spatial background suppression during four-sector replay and capture")
    args = parser.parse_args()
    try:
        result = calibrate(vars(args), args.device, args.mic_channels, four_sectors=args.four_sectors,
                           spatial_whitening=args.spatial_whitening)
        with args.output.open("x", encoding="utf-8") as out:
            print(json.dumps(result, indent=2, allow_nan=False), file=out)
    except (ValueError, EOFError, OSError, wave.Error) as exc:
        parser.error(str(exc))
    print(f"Saved {args.output}. Validate on separate recordings before deployment.")


if __name__ == "__main__":
    main()
