"""Run from repository root with python -m agilex.piper.grasp_anything."""

import argparse
from pathlib import Path

import numpy as np

from .planner import preview
from .report import save_case, save_viewer
from .samples import CASES, render


def main():
    parser = argparse.ArgumentParser(description="PiPER offline RGB-D grasp preview. No hardware.")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--case", choices=CASES, help="One synthetic fixture (default: all)")
    source.add_argument("--input", type=Path, help="Aligned RGB-D scene.npz")
    parser.add_argument("--output", type=Path, default=Path("grasp-preview"))
    parser.add_argument("--lift-mm", type=float, default=72.0)
    args = parser.parse_args()
    records = []
    names = ["custom"] if args.input else ([args.case] if args.case else CASES)
    for name in names:
        try:
            if args.input:
                with np.load(args.input, allow_pickle=False) as archive:
                    frame = dict(archive)
            else:
                frame = render(*CASES[name])
            result = preview(frame, lift_mm=args.lift_mm)
            records.append(save_case(args.output / name, frame, result))
        except (OSError, KeyError, ValueError) as exc:
            parser.error(f"{name}: {exc}")
        print(name, result["state"], "selected", result["selected"], "knots", len(result["path"]))
    save_viewer(args.output, records)
    print((args.output / "index.html").resolve())


if __name__ == "__main__":
    main()
