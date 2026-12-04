"""Explicit calibration and following for the target robot interface."""

from collections import deque
from math import exp

import numpy as np

from pose2control.joints import TARGET_SCHEMA
from .motion import JOINTS, Retargeter, describe_pose
from common.pose_observation import OBSERVATION_SCHEMA, SIDES

MAX_FRAME_AGE = 0.55
PART_NAMES = {
    "left_shoulder": "左肩", "right_shoulder": "右肩",
    "left_elbow": "左肘", "right_elbow": "右肘",
    "left_wrist": "左腕", "right_wrist": "右腕",
    "left_hip": "左髋", "right_hip": "右髋",
}
POSE_HINTS = {
    "person_not_visible": "画面中未检测到人，请选用示教者清楚入镜的画面。",
    "select_person": "请查看骨架编号，在 3D Pose 执行 select_person。",
    "target_temporarily_missing": "示教者暂时不可见，正在等待原编号恢复。",
    "target_not_visible": "已失去示教者，请查看骨架编号，在 3D Pose 执行 select_person。",
    "upper_body_occluded": "肩、肘、腕或髋部识别不完整，请让上半身到髋部完整入镜。",
}
PALM_NAMES = {"left": "左手", "right": "右手"}


class FollowSession:
    def __init__(self, robot):
        self.robot = robot
        self.retarget = Retargeter(robot)
        self.bound = False
        self.state = "idle"
        self.reason = None
        self.track = None
        self.session_id = None
        self.calibrated_track = None
        self.pose = None
        self.capture_time = None
        self.desired = None
        self.missing_keypoints = []
        self.samples = deque(maxlen=24)
        self.feedback = None
        self.export_feedback_targets = False

    def bind(self, available):
        self.hold()
        self.bound = available
        self.state = "preview" if available else "idle"
        self.reason = None
        self.pose = None
        self.track = None
        self.session_id = None
        self.calibrated_track = None
        self.capture_time = None
        self.desired = None
        self.missing_keypoints = []
        self.samples.clear()

    def hold(self):
        if self.feedback is not None and self.feedback.position is not None:
            self.robot.set_target(self.feedback.position)

    def pause(self, reason):
        if self.state == "following":
            self.hold()
            self.desired = None
            self.state = "paused"
        self.reason = reason

    def fresh(self, now):
        return self.pose is not None and self.capture_time is not None and (
            0 <= now - self.capture_time <= MAX_FRAME_AGE
        )

    def observe(self, message, now):
        if not self.bound or message.get("schema") != OBSERVATION_SCHEMA:
            return
        captured = float(message["capture_time_s"])
        if self.capture_time is not None and captured <= self.capture_time:
            return
        self.capture_time = captured
        self.pose = None
        self.missing_keypoints = message.get("missing_keypoints", [])
        if not 0 <= now - captured <= MAX_FRAME_AGE:
            self.pause("input_stale")
            return
        observed_track = message.get("track_id", self.track)
        session_id = message.get("session_id")
        if observed_track != self.track or session_id != self.session_id:
            self.session_id = session_id
            self.track = observed_track
            self.samples.clear()
            if self.calibrated_track is not None:
                self.calibrated_track = None
                self.pause("operator_changed")
                self.state = "preview"
        if not message.get("valid"):
            if message.get("reason") in ("target_not_visible", "target_temporarily_missing"):
                self.samples.clear()
            self.pause(message.get("reason") or "pose_unavailable")
            return
        try:
            self.pose = describe_pose(message["body"], message["hands"])
        except (IndexError, KeyError, TypeError, ValueError):
            self.pause("pose_geometry_unavailable")
            return
        self.samples.append((captured, self.pose))
        if self.state == "following":
            self.desired = self.retarget.solve(self.pose, self.robot.target)

    def _observation_hint(self, now):
        if not self.bound:
            return "请先开启智能控制，接入姿态识别卡。"
        if self.fresh(now):
            return None
        if self.capture_time is None:
            return "还未收到姿态帧，请确认浏览器摄像头正在采集。"
        if not 0 <= now - self.capture_time <= MAX_FRAME_AGE:
            return "姿态帧已过期，请将 Motus 保持在前台，并确认输入画面正在传送。"
        if self.reason == "upper_body_occluded" and self.missing_keypoints:
            parts = "、".join(PART_NAMES[name] for name in self.missing_keypoints
                             if name in PART_NAMES)
            if parts:
                return f"未可靠识别到{parts}。请退后一点，让上半身到髋部完整入镜。"
        return POSE_HINTS.get(self.reason, "姿态暂不可用，请让上半身到髋部完整入镜。")

    def missing_palms(self):
        return [side for side in SIDES if self.pose.arms[side].palm is None]

    def recent_poses(self, now):
        return [pose for stamp, pose in self.samples if 0 <= now - stamp <= MAX_FRAME_AGE]

    def feedback_hint(self, now):
        if self.feedback is not None and not self.feedback.fresh(now):
            return "等待 G1 joints 卡的新鲜实测反馈。"
        return None

    def calibration_hint(self, now):
        if self.state == "following":
            return "当前正在跟随，请先暂停再重新标定。"
        if not self.recent_poses(now):
            return self._observation_hint(now)
        return self.feedback_hint(now)

    def measured_position(self):
        return self.robot.target if self.feedback is None else self.feedback.position

    def calibrate(self, now):
        hint = self.calibration_hint(now)
        if hint is not None:
            raise ValueError(hint)
        candidates = self.recent_poses(now)
        pose = max(reversed(candidates),
                   key=lambda p: sum(arm.palm is not None for arm in p.arms.values()))
        measured = self.measured_position()
        self.retarget.calibrate(pose, measured)
        if self.feedback is not None:
            self.robot.set_target(measured)
        self.calibrated_track = self.track
        self.state = "calibrated"
        self.reason = None

    def calibrate_wrists(self, now):
        if self.state == "following" or self.calibrated_track is None:
            raise ValueError("请先完成上半身标定并暂停跟随。")
        hint = self.calibration_hint(now)
        if hint is not None:
            raise ValueError(hint)
        if all(side in self.retarget.wrists for side in SIDES):
            return
        measured = self.measured_position()
        target = self.robot.target.copy()
        added = []
        for pose in reversed(self.recent_poses(now)):
            added.extend(self.retarget.calibrate_wrists(pose, measured))
        if not added:
            palms = "、".join(PALM_NAMES[side] for side in SIDES if side not in self.retarget.wrists)
            raise ValueError(f"请让{palms}清楚入镜，然后补标腕部。")
        target[added] = measured[added]
        self.robot.set_target(target)

    def follow(self, now, *, publish_targets=False):
        hint = self._observation_hint(now) or self.feedback_hint(now)
        if hint is not None:
            raise ValueError(hint)
        if self.calibrated_track is None or self.track != self.calibrated_track:
            raise ValueError("请先为当前示教者执行中立姿态标定。")
        self.desired = self.retarget.solve(self.pose, self.robot.target)
        self.export_feedback_targets = publish_targets
        self.state = "following"
        self.reason = None

    def tick(self, now, interval):
        if self.state == "following":
            if self.feedback_hint(now):
                self.pause("feedback_stale")
            elif not self.fresh(now):
                self.pause("input_stale")
            else:
                delta = (self.desired - self.robot.target) * (1 - exp(-interval / 0.12))
                self.robot.set_target(self.robot.target + np.clip(delta, -interval, interval))

    def command(self, now):
        if self.state != "following" or (self.feedback is not None and not self.export_feedback_targets):
            return None
        return {"schema": TARGET_SCHEMA, "timestamp_s": now,
                "source_capture_time_s": self.capture_time,
                "joint_names": list(JOINTS), "position_rad": self.robot.target.tolist()}

    def status(self, now):
        fresh = self.fresh(now)
        position = self.measured_position()
        velocity = [None] * len(JOINTS) if self.feedback is None else self.feedback.velocity
        return {
            "state": self.state, "reason": self.reason, "observation_fresh": fresh,
            "missing_palms": self.missing_palms() if fresh else None,
            "capture_time_s": self.capture_time, "track_id": self.track,
            "calibrated": self.calibrated_track is not None,
            "uncalibrated_wrists": [side for side in SIDES if self.calibrated_track is None
                                    or side not in self.retarget.wrists],
            "calibration_hint": self.calibration_hint(now),
            "feedback_source": "joint_target_preview" if self.feedback is None else "g1_joint_stream",
            "feedback_fresh": self.feedback is not None and self.feedback.fresh(now),
            "joints": [{"name": name, "q": float(q), "dq": float(dq) if dq is not None else None,
                        "target_q": float(target) if self.feedback is None or self.calibrated_track is not None else None}
                       for name, q, dq, target in zip(
                           JOINTS, position, velocity, self.robot.target)] if position is not None else [],
        }
