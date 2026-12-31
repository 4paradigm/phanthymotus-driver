"""Run from repository root with python -m agilex.piper.grasp_anything."""

import argparse
import json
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
    source.add_argument("--plan", type=Path, help="Replay trusted JSON returned by the read-only card")
    parser.add_argument("--output", type=Path, default=Path("grasp-preview"))
    parser.add_argument("--lift-mm", type=float, default=72.0)
    args = parser.parse_args()
    if args.plan:
        try:
            plan = json.loads(args.plan.read_text(encoding="utf-8"))
            if (
                plan["state"] not in ("PREVIEW", "NO_FEASIBLE_PATH")
                or plan["executed"] is not False
                or plan["executable"] is not False
                or plan["frame"] != "base_link"
            ):
                raise ValueError("Expected a read-only preview")
            view = plan.pop("view")
            args.output.mkdir(parents=True, exist_ok=True)
            save_viewer(
                args.output,
                [{"name": "custom", "plan": plan, "points": view["points"], "overlay": view["overlay"]}],
            )
        except (OSError, KeyError, ValueError, TypeError) as exc:
            parser.error(f"Invalid card plan: {exc}")
        print((args.output / "index.html").resolve())
        return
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
