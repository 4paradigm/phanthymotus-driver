"""Fit original Q1 ISP JPEGs on the host with camera_rgb.rectify disabled.

See also deep_robotics/s10_pro/tools/calibrate_chessboard.py for its fixed lanes.
Q1 fits the published image size and checks held-out views before writing YAML.
"""

import argparse
import time
from datetime import date
from pathlib import Path

import cv2
import numpy as np
import yaml

from camera_calibration import FRAME_ID, HOLDOUT, MIN_TRAIN, validate


DEFAULT_TOPIC = "/primebot_q1/camera_rgb"


def capture(topic):
    """Subscribe to the existing card, without opening the ISP or its relay."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage

    rclpy.init()
    node = rclpy.create_node("q1_checkerboard")
    latest = []
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(CompressedImage, topic, latest.append, qos)
        while True:
            deadline = time.monotonic() + 8
            while not latest:
                if time.monotonic() >= deadline:
                    raise ValueError(f"No RGB frame on {topic}. Check camera_rgb, --topic and DDS settings.")
                rclpy.spin_once(node, timeout_sec=0.5)
            msg = latest.pop()
            if msg.header.frame_id != FRAME_ID or msg.format != "jpeg":
                raise ValueError("Unexpected camera frame or encoding")
            yield bytes(msg.data)
            time.sleep(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def collect(folder, board, live, topic=DEFAULT_TOPIC):
    if live:
        folder.mkdir(parents=True, exist_ok=False)
        images = capture(topic)
    else:
        paths = sorted(p for p in folder.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        images = (p.read_bytes() for p in paths)
    views, size = [], None
    for data in images:
        gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        if gray is None:
            raise ValueError("Unreadable input image")
        if size is not None and size != gray.shape[::-1]:
            raise ValueError("Mixed resolutions. Use one unchanged camera profile.")
        size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCornersSB(gray, board)
        if not ok:
            print("Show the full board with its white border.", flush=True)
            continue
        corners = corners.reshape(-1, 2)
        # Reject repeat poses, including detectors flipping the grid by 180 degrees.
        if any(min(np.linalg.norm(old - c, axis=1).mean() for c in (corners, corners[::-1]))
               < 0.025 * min(size) for old in views):
            print("Move or tilt the board.", flush=True)
            continue
        views.append(corners)
        if live:
            (folder / f"{len(views):03}.jpg").write_bytes(data)
            print(f"Accepted {len(views)}/25 at {size}. Change position and tilt.", flush=True)
            if len(views) == 25:
                break
    return views, size


def fit(views, size, board, square_mm):
    if len(views) < MIN_TRAIN + HOLDOUT:
        raise ValueError(f"Need {MIN_TRAIN + HOLDOUT} distinct usable views, found {len(views)}")
    points = np.zeros((board[0] * board[1], 3), np.float32)
    points[:, :2] = np.mgrid[:board[0], :board[1]].T.reshape(-1, 2) * square_mm
    test = set(np.linspace(0, len(views) - 1, HOLDOUT, dtype=int))
    train = [c for i, c in enumerate(views) if i not in test]
    if np.any(np.ptp(np.vstack(train), axis=0) < np.array(size) * 0.7):
        raise ValueError("Cover more of the image, including corners and edges.")
    # Edge coverage is sparse. An unconstrained k3 can fold the projection
    # outside the board samples even when held-out reprojection error is low.
    rms, k, d, rotations, _ = cv2.calibrateCamera(
        [points] * len(train), train, size, None, None, flags=cv2.CALIB_FIX_K3 | cv2.CALIB_USE_LU)
    normals = [cv2.Rodrigues(r)[0][:, 2] for r in rotations]
    if np.any(np.ptp(normals, axis=0)[:2] < 0.3):
        raise ValueError("Tilt the board left/right and up/down across views.")
    errors = []
    for i in test:
        ok, r, t = cv2.solvePnP(points, views[i], k, d)
        if not ok:
            raise ValueError("Unable to determine test board pose")
        projected, _ = cv2.projectPoints(points, r, t, k, d)
        residuals = projected.reshape(-1, 2) - views[i]
        errors.append(float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1)))))
    if not np.isfinite(errors).all():
        raise ValueError("Non-finite test error")
    doc = {
        "camera_name": FRAME_ID, "image_width": size[0], "image_height": size[1],
        "camera_matrix": {"rows": 3, "cols": 3, "data": k.ravel().tolist()},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": 5, "data": d.ravel().tolist()},
        "checkerboard": {"measured_on": date.today().isoformat(), "inner_corners": list(board),
                         "square_mm": square_mm, "train_views": len(train), "test_views": len(test),
                         "train_rms_px": float(rms), "worst_test_rms_px": max(errors)},
    }
    validate(doc)
    return doc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Original camera_rgb JPEGs or lossless PNGs")
    parser.add_argument("--capture", action="store_true", help="Collect 25 poses via ROS 2 into a new folder")
    parser.add_argument("--topic", default=DEFAULT_TOPIC, help="RGB topic for --capture (default: %(default)s)")
    parser.add_argument("--board", type=int, nargs=2, default=(9, 6), metavar=("COLS", "ROWS"))
    parser.add_argument("--square-mm", type=float, default=25.0)
    parser.add_argument("--output", type=Path, default=Path("camera_rgb.yaml"))
    args = parser.parse_args()
    if min(args.board) < 3 or not np.isfinite(args.square_mm) or args.square_mm <= 0:
        parser.error("Use inner corner counts >= 3 and a positive square size in mm")
    if args.output.exists():
        parser.error("Output exists. Choose a new --output path.")
    try:
        views, size = collect(args.folder, tuple(args.board), args.capture, args.topic)
        doc = fit(views, size, tuple(args.board), args.square_mm)
        with args.output.open("x", encoding="utf-8") as f:
            yaml.safe_dump(doc, f, sort_keys=False)
        print(args.output, doc["checkerboard"])
    except (ValueError, OSError, cv2.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
