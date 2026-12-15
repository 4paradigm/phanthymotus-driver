"""Offline R1 chessboard camera calibration (requires numpy and OpenCV).

Example:
  python unitree/r1/tools/calibrate_chessboard.py ./frames --camera camera_main --out ./calib_out

Reads *.jpg/*.png images from the target directory, solves intrinsic matrix K
and distortion coefficients D for either plumb_bob or fisheye/equidistant, and
writes calibration.json compatible with R1_CAMERA_CALIBRATION_PATH.
"""
from __future__ import annotations

import argparse
from datetime import date
import json
from pathlib import Path

import cv2
import numpy as np


def _collect_frames(frames_dir: Path) -> list[Path]:
    paths = []
    for pattern in ("*.jpg", "*.jpeg", "*.png"):
        paths.extend(frames_dir.glob(pattern))
    return sorted(set(paths))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path, help="Directory of chessboard frames (*.jpg / *.png)")
    parser.add_argument(
        "--camera",
        required=True,
        choices=["camera_main", "camera_left", "camera_right", "camera_depth"],
    )
    parser.add_argument(
        "--model",
        default="plumb_bob",
        choices=["plumb_bob", "fisheye"],
        help="Calibration distortion model (default: plumb_bob)",
    )
    parser.add_argument("--cols", type=int, default=9, help="Inner corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="Inner corners vertically")
    parser.add_argument("--square", type=float, default=0.025, help="Checkerboard square size in metres")
    parser.add_argument("--out", required=True, type=Path, help="Output directory")
    args = parser.parse_args()

    obj_pts = np.zeros((args.cols * args.rows, 3), np.float32)
    obj_pts[:, :2] = np.mgrid[:args.cols, :args.rows].T.reshape(-1, 2) * args.square

    img_points, names, size = [], [], None
    for path in _collect_frames(args.frames):
        gray = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        current = gray.shape[::-1]
        if size is not None and current != size:
            raise ValueError(f"{path}: inconsistent frame size {current} != {size}")
        size = current
        ok, corners = cv2.findChessboardCornersSB(
            gray, (args.cols, args.rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if ok:
            img_points.append(corners)
            names.append(path.name)

    if len(img_points) < 15 or size is None:
        raise ValueError(f"Only {len(img_points)} boards detected; need at least 15 varied poses")

    if args.model == "fisheye":
        obj = [obj_pts.reshape(-1, 1, 3).astype(np.float64) for _ in img_points]
        img = [corners.reshape(-1, 1, 2).astype(np.float64) for corners in img_points]
        k = np.zeros((3, 3), dtype=np.float64)
        d = np.zeros((4, 1), dtype=np.float64)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
        rms, k, d, rotations, translations = cv2.fisheye.calibrate(
            obj,
            img,
            size,
            k,
            d,
            flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW,
            criteria=criteria,
        )
        out_model = "equidistant"
        errors = []
        for pts_i, r_i, t_i in zip(img, rotations, translations):
            projected, _ = cv2.fisheye.projectPoints(obj[0], r_i, t_i, k, d)
            errors.append(float(np.sqrt(np.mean(np.sum((projected - pts_i) ** 2, axis=2)))))
    else:
        obj = [obj_pts.copy() for _ in img_points]
        rms, k, d, rotations, translations = cv2.calibrateCamera(
            obj, img_points, size, None, None
        )
        out_model = "plumb_bob"
        errors = []
        for pts_i, r_i, t_i in zip(img_points, rotations, translations):
            projected, _ = cv2.projectPoints(obj_pts, r_i, t_i, k, d)
            errors.append(float(np.sqrt(np.mean(np.sum((projected - pts_i) ** 2, axis=2)))))

    coverage = np.zeros((6, 8), int)
    for corners in img_points:
        for x, y in corners.reshape(-1, 2):
            coverage[min(5, max(0, int(y * 6 / size[1]))), min(7, max(0, int(x * 8 / size[0])))] += 1

    cal = {
        "camera": args.camera,
        "id": f"unitree/r1/{args.camera}",
        "width": int(size[0]),
        "height": int(size[1]),
        "distortion_model": out_model,
        "K": [float(v) for v in k.ravel().tolist()],
        "D": [float(v) for v in d.ravel().tolist()],
        "source": "measured",
        "measured_on": date.today().isoformat(),
        "frames_used": len(img_points),
        "rms_px": float(rms),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "calibration.json").write_text(json.dumps(cal, indent=2), encoding="utf-8")
    (args.out / "report.json").write_text(
        json.dumps({"per_view": dict(zip(names, errors)), "coverage": coverage.tolist()}, indent=2),
        encoding="utf-8",
    )
    print(f"{args.camera} ({out_model}): {len(img_points)} boards; RMS {rms:.3f} px")
    print(f"Saved {(args.out / 'calibration.json')}")


if __name__ == "__main__":
    main()
