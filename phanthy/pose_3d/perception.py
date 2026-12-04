"""MediaPipe RGB input and Motus skeleton messages."""

import cv2
import mediapipe as mp
import numpy as np

from common.pose_observation import OBSERVATION_SCHEMA, SIDES
from tracking import PersonTracks

BODY_INDEX = (11, 12, 13, 14, 15, 16, 23, 24)
BODY_NAMES = ("left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
              "left_wrist", "right_wrist", "left_hip", "right_hip")
HAND_NAMES = (
    "wrist", "thumb_cmc", "thumb_mcp", "thumb_ip", "thumb_tip",
    "index_mcp", "index_pip", "index_dip", "index_tip",
    "middle_mcp", "middle_pip", "middle_dip", "middle_tip",
    "ring_mcp", "ring_pip", "ring_dip", "ring_tip",
    "pinky_mcp", "pinky_pip", "pinky_dip", "pinky_tip",
)
BODY_EDGES = [(0, 1), (0, 2), (2, 4), (1, 3), (3, 5), (0, 6), (1, 7), (6, 7)]
HAND_EDGES = [(0, 1), (0, 5), (0, 17), (5, 9), (9, 13), (13, 17)] + [
    (base + joint, base + joint + 1)
    for base in (1, 5, 9, 13, 17)
    for joint in range(3)
]


def _xyz(points):
    return [[p.x, p.y, p.z] for p in points]


def _score(point):
    return float(point.visibility if point.visibility is not None else 1.0)


def _clothing_sample(frame, torso):
    """Four small interior chest patches; only used to reconnect a solitary track."""
    height, width = frame.shape[:2]
    left, right, left_hip, right_hip = torso * [width, height]
    across = right - left
    span = np.linalg.norm(across)
    down = (left_hip + right_hip - left - right) / 2
    length = np.linalg.norm(down)
    if span < 12 or length < 12:
        return None
    down *= min(span, length) / length
    radius = max(2, int(span * 0.05))
    patches = []
    for depth in (.25, .60):
        for fraction in (.30, .70):
            x, y = np.rint(left + fraction * across + depth * down).astype(int)
            if x < radius or y < radius or x + radius >= width or y + radius >= height:
                return None
            patch = frame[y-radius:y+radius+1, x-radius:x+radius+1]
            patches.append(np.median(patch, axis=(0, 1)))
    colors = cv2.cvtColor(np.uint8([patches]), cv2.COLOR_BGR2LAB)[0].astype(float)
    return span / width, colors


class PoseDetector:
    def __init__(self, assets):
        vision = mp.tasks.vision
        base = mp.tasks.BaseOptions
        self.pose = vision.PoseLandmarker.create_from_options(
            vision.PoseLandmarkerOptions(
                base_options=base(model_asset_path=str(assets / "pose.task")),
                running_mode=vision.RunningMode.VIDEO, num_poses=3,
            )
        )
        self.hand = vision.HandLandmarker.create_from_options(
            vision.HandLandmarkerOptions(
                base_options=base(model_asset_path=str(assets / "hand.task")),
                running_mode=vision.RunningMode.VIDEO, num_hands=4,
            )
        )
        self.timestamp_ms = -1
        self.tracks = PersonTracks()
        self.selected = None
        self.needs_selection = False

    def reset(self):
        self.tracks = PersonTracks()
        self.selected = None
        self.needs_selection = False

    def close(self):
        self.pose.close()
        self.hand.close()

    def detect(self, jpeg, capture_time, selection=None):
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return {"schema": OBSERVATION_SCHEMA, "capture_time_s": capture_time,
                    "valid": False, "reason": "invalid_image"}, None
        height, width = frame.shape[:2]
        scale = np.array([width, height])
        timestamp = max(self.timestamp_ms + 1, int(capture_time * 1000))
        self.timestamp_ms = timestamp
        image = mp.Image(image_format=mp.ImageFormat.SRGB,
                         data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        pose = self.pose.detect_for_video(image, timestamp)
        observation = {"schema": OBSERVATION_SCHEMA, "capture_time_s": capture_time,
                       "valid": False, "reason": "person_not_visible"}
        preview = {"image_size": [width, height], "timestamp": capture_time,
                   "keypoint_names": list(BODY_NAMES), "skeleton": list(BODY_EDGES),
                   "selectable": True, "count": 0, "persons": []}
        detected = []
        for body, world in zip(pose.pose_landmarks, pose.pose_world_landmarks):
            points = [[body[i].x * width, body[i].y * height, _score(body[i])] for i in BODY_INDEX]
            torso = np.asarray([[body[i].x, body[i].y] for i in (11, 12, 23, 24)])
            if np.isfinite(points).all():
                detected.append((points, torso, world))
        # Hip estimates can jump outside the image on an upper-body webcam crop.
        # Match at the shoulders; a weak detection can still be drawn without an ID.
        visible = [i for i, (points, _, _) in enumerate(detected)
                   if min(points[0][2], points[1][2]) >= 0.5]
        centers = [detected[i][1][:2].mean(axis=0) for i in visible]
        ids = [None] * len(detected)
        clothing = _clothing_sample(frame, detected[0][1]) if len(detected) == 1 and visible else None
        tracks = self.tracks.update(centers, capture_time, selected=self.selected,
                                    clothing=clothing, person_count=len(detected))
        for i, track in zip(visible, tracks):
            ids[i] = track
        if selection is not None:
            self.selected = selection
        elif self.selected is None:
            if len(ids) > 1:
                self.needs_selection = True
            elif len(ids) == 1 and not self.needs_selection:
                self.selected = ids[0]
        preview["count"] = len(ids)
        preview["selected_track_id"] = self.selected
        for track_id, (points, _, _) in zip(ids, detected):
            if track_id is None:
                continue
            xy = np.asarray(points)[:, :2]
            preview["persons"].append({"id": track_id, "keypoints": points,
                                       "activity": "示教者" if track_id == self.selected else "候选",
                                       "bbox": [*xy.min(axis=0), *xy.max(axis=0)]})
        observation["track_id"] = self.selected
        if self.selected is None or self.selected not in ids:
            if self.selected is not None:
                observation["reason"] = ("target_temporarily_missing"
                                         if self.tracks.remembers(self.selected) else "target_not_visible")
            elif ids:
                observation["reason"] = "select_person"
            return observation, preview

        index = ids.index(self.selected)
        points, torso, world = detected[index]
        missing = [name for name, point in zip(BODY_NAMES, points) if point[2] < 0.5]
        if missing:
            observation.update(reason="upper_body_occluded", missing_keypoints=missing)
            return observation, preview

        world_body = _xyz(world)
        if not np.isfinite(world_body).all():
            observation["reason"] = "invalid_world_points"
            return observation, preview

        hands = self.hand.detect_for_video(image, timestamp)
        wrists = np.asarray(points[4:6])[:, :2]
        other_wrists = [point[:2] for i, (candidate, _, _) in enumerate(detected)
                        if i != index for point in candidate[4:6] if point[2] >= 0.5]
        shoulder_width = np.linalg.norm((torso[0] - torso[1]) * scale)
        max_distance = max(25, 0.55 * shoulder_width)
        matches = [[], []]
        for hand, world in zip(hands.hand_landmarks, hands.hand_world_landmarks):
            pixels = [[p.x * width, p.y * height, 1.0] for p in hand]
            xyz = _xyz(world)
            if not np.isfinite(pixels).all() or not np.isfinite(xyz).all():
                continue
            distances = np.linalg.norm(wrists - pixels[0][:2], axis=1)
            index = int(np.argmin(distances))
            if other_wrists and np.min(np.linalg.norm(np.asarray(other_wrists) - pixels[0][:2], axis=1)) < distances[index] + 8:
                continue
            if distances[index] <= max_distance and abs(distances[0] - distances[1]) >= 8:
                matches[index].append((pixels, xyz))

        world_hands = {}
        for index, (side, candidates) in enumerate(zip(SIDES, matches)):
            if len(candidates) != 1:
                continue
            pixels, world_hands[side] = candidates[0]
            offset = len(points)
            preview["skeleton"].extend((offset + a, offset + b) for a, b in HAND_EDGES)
            preview["skeleton"].append((4 + index, offset))
            preview["keypoint_names"].extend(f"{side}_hand_{name}" for name in HAND_NAMES)
            points.extend(pixels)
        observation.update(valid=True, reason=None, body=world_body, hands=world_hands)
        return observation, preview
