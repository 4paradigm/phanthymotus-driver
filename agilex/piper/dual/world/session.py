"""Stable observations from the three color cameras."""

import numpy as np

from . import geometry as geo
from .streams import decode, stationary


def separation(a, b):
    return float(np.linalg.norm(a - b, axis=1).mean())


class Session:
    def __init__(self, width_mm):
        if not np.isfinite(width_mm) or width_mm <= 0:
            raise ValueError("请填写棋盘长边 10 格总宽度，单位 mm")
        self.width = width_mm
        self.images = {v: [] for v in geo.VIEWS}
        self.sizes = {}
        self.cameras = {}
        self.samples = {s: [] for s in geo.ARMS}
        self.anchor = None
        self.previous = None
        self.candidate = None

    def summary(self):
        return {
            "width_mm": self.width,
            "images": {v: len(rows) for v, rows in self.images.items()},
            "rms_px": {v: c["rms_px"] for v, c in self.cameras.items()},
            "poses": {s: len(rows) for s, rows in self.samples.items()},
            "holdout": self.candidate["holdout"] if self.candidate else None,
            "base_spacing_mm": self.candidate["base_spacing_mm"] if self.candidate else None,
        }

    def clear_poses(self):
        self.samples = {s: [] for s in geo.ARMS}
        self.anchor = self.previous = self.candidate = None

    def fit(self, view):
        if view in self.cameras:
            raise ValueError("此相机已完成内参标定")
        if view not in geo.VIEWS or not self.images[view]:
            raise ValueError("请先采集相机内参样本")
        self.cameras[view] = geo.intrinsics(self.images[view], self.width, self.sizes[view])
        self.clear_poses()

    def capture(self, stage, view, joints, frames):
        if stage not in ("lens", "arm") or view not in (geo.VIEWS if stage == "lens" else geo.ARMS):
            raise ValueError("采样阶段或相机选择无效")
        if stage == "arm" and len(self.cameras) != 3:
            raise ValueError("请先完成三路相机内参")
        if stage == "lens" and view in self.cameras:
            raise ValueError("此相机已完成内参标定")
        views = [view] if stage == "lens" else [view, "front"]
        result = {"accepted": False}
        found = {}
        for key in views:
            if key not in frames:
                self.previous = None
                raise ValueError(f"{key} 图像未到达或已过期")
            stamp, jpg = frames[key]
            gray = decode(jpg)
            size = gray.shape[::-1]
            if size != self.sizes.setdefault(key, size):
                raise ValueError(f"{key} 分辨率发生变化，请重新标定")
            found[key] = geo.detect(gray)
        try:
            if any(c is None for c in found.values()):
                self.previous = None
                raise ValueError("保持完整棋盘和四周白边可见")
            stamp = frames[view][0]
            current = found[view]
            prev = self.previous
            self.previous = (stage, view, stamp, current)
            if (
                prev is None
                or prev[:2] != (stage, view)
                or not 0 < stamp - prev[2] < 1.5
                or separation(prev[3], current) > 1.5
            ):
                raise ValueError("等待棋盘稳定")
            if stage == "lens":
                images = self.images[view]
                if len(images) >= 30:
                    raise ValueError("已采满，请计算内参")
                if any(separation(old, current) < 0.02 * self.sizes[view][0] for old in images):
                    raise ValueError("请改变棋盘倾角、距离或画面位置")
                images.append(current)
            else:
                self._arm(view, joints[view], stamp, frames["front"][0], current, found["front"])
            result.update(accepted=True, message="已记录，请换一个姿态")
        except ValueError as exc:
            result["message"] = str(exc)
        return result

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
        self.candidate = None

    def solve(self):
        self.candidate = geo.solve(self.samples, self.cameras, self.anchor, self.width)
