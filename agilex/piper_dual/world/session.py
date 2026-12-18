"""Stable observations from the three color cameras."""

import cv2
import numpy as np

from . import geometry as geo
from .streams import decode, stationary


def separation(a, b):
    return float(np.linalg.norm(a - b, axis=1).mean())


def observe(frames, views):
    """Detect each camera's board once. The two wrists share the front observation."""
    detections = {}
    for view in views:
        if view not in frames:
            detections[view] = None
            continue
        stamp, jpeg = frames[view]
        try:
            gray = decode(jpeg)
            pixels = geo.detect(gray)
        except (ValueError, cv2.error):
            detections[view] = None
            continue
        detections[view] = stamp, gray.shape[::-1], pixels
    return detections


class Session:
    def __init__(self, width_mm, cameras=None, mounts=None):
        if not np.isfinite(width_mm) or width_mm <= 0:
            raise ValueError("请填写棋盘长边 10 格总宽度，单位 mm")
        self.width = width_mm
        self.images = {v: [] for v in geo.VIEWS}
        self.cameras = dict(cameras or {})
        self.sizes = {v: tuple(c["size"]) for v, c in self.cameras.items()}
        self.mounts = mounts
        minimum = (geo.REUSE_TRAIN if mounts else geo.MIN_TRAIN) + geo.HOLDOUT
        self.targets = dict.fromkeys(geo.ARMS, minimum)
        self.samples = {s: [] for s in geo.ARMS}
        self.anchor = None
        self.previous = {}
        self.candidate = None

    def summary(self):
        return {
            "width_mm": self.width,
            "images": {v: len(rows) for v, rows in self.images.items()},
            "rms_px": {v: c["rms_px"] for v, c in self.cameras.items()},
            "poses": {s: len(rows) for s, rows in self.samples.items()},
            "pose_targets": self.targets.copy(),
            "reuse_mounts": bool(self.mounts),
            "holdout": self.candidate["holdout"] if self.candidate else None,
            "base_spacing_mm": self.candidate["base_spacing_mm"] if self.candidate else None,
        }

    def _stable(self, view, detection):
        camera = "Front camera" if view == "front" else f"{view.title()} wrist"
        if detection is None or detection[2] is None:
            self.previous.pop(view, None)
            if detection is None:
                raise ValueError(f"{camera} image unavailable.")
            raise ValueError(f"{camera} could not detect the full board. Check visibility and glare.")
        stamp, size, pixels = detection
        if size != self.sizes.setdefault(view, size):
            raise ValueError(f"{camera} resolution changed. Repeat camera setup.")
        previous = self.previous.get(view)
        self.previous[view] = stamp, pixels
        if previous is None:
            raise ValueError(f"{camera} needs two consecutive full board detections.")
        if not 0 < stamp - previous[0] < 1.5:
            raise ValueError(f"{camera} frames repeated or arrived too far apart.")
        drift = separation(previous[1], pixels)
        if drift > 1.5:
            raise ValueError(f"{camera} corner drift {drift:.2f} px exceeds 1.5 px.")
        return stamp, pixels

    def capture_lenses(self, detections):
        messages = {}
        for view, detection in detections.items():
            if view in self.cameras:
                continue
            images = self.images[view]
            try:
                _, pixels = self._stable(view, detection)
                if any(separation(old, pixels) < 0.02 * self.sizes[view][0] for old in images):
                    raise ValueError("请改变角度或位置")
                images.append(pixels)
                messages[view] = "已采集"
                if len(images) >= geo.MIN_INTRINSIC:
                    self.cameras[view] = geo.intrinsics(images, self.width, self.sizes[view])
                    messages[view] = "完成"
            except (ValueError, cv2.error) as exc:
                if len(images) >= 30:
                    images.pop(0)
                messages[view] = "增加倾斜角度" if isinstance(exc, cv2.error) else str(exc)
        return messages

    def _arm(self, view, history, stamp, front_stamp, pixels, front, target=None):
        if abs(stamp - front_stamp) > 0.25:
            raise ValueError("Front and wrist timestamps differ by more than 250 ms.")
        if self.anchor is not None and separation(self.anchor, front) > 3:
            raise ValueError("Board moved in the front camera during calibration.")
        q = stationary(history, stamp)
        if target is not None and np.max(np.abs(np.degrees(q) - target)) > 1.0:
            raise ValueError("Arm is outside the target pose tolerance.")
        fk = geo.chain(q)[-1]
        for old, _ in self.samples[view]:
            if np.linalg.norm(fk[:3, 3] - old[:3, 3]) < 15 and geo.angle_deg(fk[:3, :3].T @ old[:3, :3]) < 5:
                raise ValueError("Duplicate pose. Check the sampling route.")
        camera = geo.board_pose(pixels, self.cameras[view], self.width)
        if self.anchor is None:
            self.anchor = front
        self.samples[view].append((fk, camera))
        self.candidate = None

    def solve(self):
        self.candidate = geo.solve(self.samples, self.cameras, self.anchor, self.width, self.mounts)
