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
        if detection is None or detection[2] is None:
            self.previous.pop(view, None)
            raise ValueError("画面不可用" if detection is None else "请露出完整棋盘")
        stamp, size, pixels = detection
        if size != self.sizes.setdefault(view, size):
            raise ValueError("分辨率变化，请在 Calibrate cameras 选择 Refit all")
        previous = self.previous.get(view)
        self.previous[view] = stamp, pixels
        if not previous or not 0 < stamp - previous[0] < 1.5 or separation(previous[1], pixels) > 1.5:
            raise ValueError("等待棋盘稳定")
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

    def capture_arms(self, detections, joints):
        stable, messages = {}, {}
        for view, detection in detections.items():
            try:
                stable[view] = self._stable(view, detection)
            except ValueError as exc:
                messages[view] = str(exc)
        if "front" not in stable:
            return {"front": messages["front"]}
        front_stamp, front = stable["front"]
        for side in geo.ARMS:
            if side not in stable:
                continue
            try:
                stamp, pixels = stable[side]
                self._arm(side, joints[side], stamp, front_stamp, pixels, front)
                messages[side] = "已记录"
            except (ValueError, cv2.error) as exc:
                messages[side] = "棋盘位姿不可用" if isinstance(exc, cv2.error) else str(exc)
        return messages

    def _arm(self, view, history, stamp, front_stamp, pixels, front):
        if abs(stamp - front_stamp) > 0.25:
            raise ValueError("等待全局相机与腕部画面同步")
        if self.anchor is not None and separation(self.anchor, front) > 3:
            raise ValueError("全局棋盘位置已变化，请恢复原位或重采双臂")
        q = stationary(history, stamp)
        fk = geo.chain(q)[-1]
        for old, _ in self.samples[view]:
            if np.linalg.norm(fk[:3, 3] - old[:3, 3]) < 15 and geo.angle_deg(fk[:3, :3].T @ old[:3, :3]) < 5:
                raise ValueError("姿态重复，请改变手腕朝向")
        camera = geo.board_pose(pixels, self.cameras[view], self.width)
        if self.anchor is None:
            self.anchor = front
        self.samples[view].append((fk, camera))
        # Begin collecting the three validation poses only after the fit
        # can use two distinct rotation axes.
        rows = self.samples[view]
        if not self.mounts and len(rows) == self.targets[view] - geo.HOLDOUT and not geo.diverse_turns(rows):
            self.targets[view] += 1
        self.candidate = None

    def solve(self):
        self.candidate = geo.solve(self.samples, self.cameras, self.anchor, self.width, self.mounts)
