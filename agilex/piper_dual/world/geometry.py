"""PiPER world calibration. Matrices map source into destination, in mm."""

from functools import lru_cache
from xml.etree import ElementTree

import cv2
import numpy as np

from agilex.piper_shared.monitor import JOINT_NAMES, RESOURCE_DIR
from agilex.piper_shared.user_motion import euler, rotation

ARMS = ("left", "right")
VIEWS = ("front", *ARMS)
PATTERN = (9, 6)
BOARD_URL = "https://cdn.jsdelivr.net/gh/opencv/opencv@4.11.0/doc/pattern.png"
MIN_INTRINSIC = 8
MIN_TRAIN = 6
REUSE_TRAIN = 3
HOLDOUT = 3


def rigid(r, t):
    matrix = np.eye(4)
    matrix[:3, :3] = r
    matrix[:3, 3] = np.ravel(t)
    return matrix


def pose(matrix):
    return [*matrix[:3, 3].tolist(), *euler(matrix[:3, :3])]


def from_pose(values):
    return rigid(rotation(values[3:]), values[:3])


@lru_cache(maxsize=1)
def origins():
    """Read the six local Z revolutes from PiPER's original URDF."""
    robot = ElementTree.parse(RESOURCE_DIR / "upstream" / "piper_description.urdf")
    result = []
    for name in JOINT_NAMES:
        joint = robot.find(f"joint[@name='{name}']")
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ") * 1000
        rpy = np.fromstring(origin.get("rpy"), sep=" ")
        result.append(rigid(rotation(np.degrees(rpy)), xyz))
    return result


def chain(q):
    frames = [np.eye(4)]
    for origin, angle in zip(origins(), q):
        frames.append(frames[-1] @ origin @ rigid(rotation((0, 0, np.degrees(angle))), [0] * 3))
    return frames


def points(width_mm):
    # Measure all ten squares on the long edge, excluding the white margin.
    xy = np.mgrid[: PATTERN[0], : PATTERN[1]].T.reshape(-1, 2)
    return np.column_stack((xy, np.zeros(len(xy)))).astype(np.float32) * (width_mm / 10)


def detect(gray):
    found, corners = cv2.findChessboardCornersSB(gray, PATTERN)
    if not found:
        # An oblique wrist view can lose the SB grid even with all squares visible.
        found, corners = cv2.findChessboardCorners(gray, PATTERN)
        if not found:
            return None
        corners = cv2.cornerSubPix(
            gray,
            corners,
            (4, 4),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
        )
    # The 10 x 7 board has a black and a white short-edge start. Canonicalize
    # the origin via two interior squares, even with a wrist turned upside down.
    grid = corners.reshape(6, 9, 2)
    a, b = (np.rint(grid[:2, i : i + 2].mean(axis=(0, 1))).astype(int) for i in (0, 1))
    if gray[a[1], a[0]] > gray[b[1], b[0]]:
        corners = corners[::-1]
    return corners.reshape(-1, 2).copy()


def intrinsics(images, width_mm, size):
    if len(images) < MIN_INTRINSIC:
        raise ValueError(f"至少需要 {MIN_INTRINSIC} 个不同角度的棋盘样本")
    obj = points(width_mm)
    rms, k, d, rvecs, _ = cv2.calibrateCamera(
        [obj] * len(images), images, size, None, None, flags=cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
    )
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rvecs])
    if (
        not np.isfinite([rms, *k.ravel(), *d.ravel()]).all()
        or not 0 < k[0, 2] < size[0]
        or not 0 < k[1, 2] < size[1]
        or np.linalg.norm(np.ptp(normals, axis=0)) < 0.25
    ):
        raise ValueError("内参解不稳定，请增加倾斜角度并覆盖画面各区域")
    return {"K": k.tolist(), "D": d.ravel().tolist(), "size": list(size), "rms_px": rms}


def board_pose(pixels, camera, width_mm):
    k, d = np.array(camera["K"]), np.array(camera["D"])
    ok, rv, tv = cv2.solvePnP(points(width_mm), pixels, k, d)
    if not ok or tv[2, 0] <= 0 or not np.isfinite([rv, tv]).all():
        raise ValueError("棋盘位姿不可用")
    return rigid(cv2.Rodrigues(rv)[0], tv)


def wrist_projection(profile, side, joints, front_pixels, width_mm):
    """Expected inner corners in the moving camera from the fixed camera's observation."""
    front = board_pose(front_pixels, profile["cameras"]["front"], width_mm)
    wrist = (
        np.asarray(profile["world_from_base"][side])
        @ chain(joints)[-1]
        @ np.asarray(profile["link6_from_camera"][side])
    )
    board = np.linalg.inv(wrist) @ np.asarray(profile["world_from_front"]) @ front
    camera = profile["cameras"][side]
    k, d = np.asarray(camera["K"]), np.asarray(camera["D"])
    xyz = (board[:3, :3] @ points(width_mm).T + board[:3, 3:]).T
    # Reject rays outside the camera before evaluating the distortion polynomial.
    xyz = xyz[xyz[:, 2] > 0]
    uv = (xyz @ k.T)[:, :2] / xyz[:, 2:]
    visible = xyz[np.all((uv >= 12) & (uv < np.array(camera["size"]) - 12), axis=1)]
    if not len(visible):
        return uv[:0]
    return cv2.projectPoints(visible, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)


def angle_deg(r):
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))))


def diverse_turns(train):
    initial = train[0][0][:3, :3]
    turns = [cv2.Rodrigues(f[:3, :3].T @ initial)[0].ravel() for f, _ in train]
    return np.linalg.svd(turns, compute_uv=False)[1] >= np.deg2rad(10)


def fit_mount(train):
    """Solve C_T_board @ board_T_base = C_T_link6 @ link6_T_base."""
    cameras = [c for _, c in train]
    links = [np.linalg.inv(f) for f, _ in train]
    if not diverse_turns(train):
        raise ValueError("请围绕至少两个不同方向转动手腕，再增加姿态")
    rb, tb, rc, tc = cv2.calibrateRobotWorldHandEye(
        [c[:3, :3] for c in cameras],
        [c[:3, 3:] for c in cameras],
        [f[:3, :3] for f in links],
        [f[:3, 3:] for f in links],
    )
    base, wrist = rigid(rb, tb), rigid(rc, tc)
    if not np.isfinite([base, wrist]).all() or min(np.linalg.det(rb), np.linalg.det(rc)) < 0.99:
        raise ValueError("手眼求解退化，请增加不同方向的姿态")
    return base, wrist


def hand_eye(samples, mount=None):
    required = (MIN_TRAIN if mount is None else REUSE_TRAIN) + HOLDOUT
    if len(samples) < required:
        raise ValueError(f"每臂至少 {required} 个姿态，末 {HOLDOUT} 个留作验证")
    train = samples[:-HOLDOUT]
    if mount is None:
        base, wrist = fit_mount(train)
        mount = np.linalg.inv(wrist)
    else:
        # With fixed wrist mounts each view independently locates the base.
        # Project the mean rotation back onto SO(3).
        wrist = np.linalg.inv(mount)
        mean = np.mean([np.linalg.inv(c) @ wrist @ np.linalg.inv(f) for f, c in train], axis=0)
        u, _, vt = np.linalg.svd(mean[:3, :3])
        if np.linalg.det(u @ vt) < 0:
            raise ValueError("基座观测不一致，请核对腕部相机安装并重采")
        base = rigid(u @ vt, mean[:3, 3])
    errors = []
    for f, c in samples[-HOLDOUT:]:
        # Independently reconstruct link6 from a held-out image and compare to FK.
        delta = np.linalg.inv(base @ f) @ np.linalg.inv(c) @ wrist
        errors.append({"mm": float(np.linalg.norm(delta[:3, 3])), "deg": angle_deg(delta[:3, :3])})
    return base, mount, errors


def world_frame(left, right):
    """Board lies flat. Orient its normal toward the robot base +Z axes."""
    z = np.array([0.0, 0.0, 1.0])
    if left[2, 2] * right[2, 2] <= 0:
        raise ValueError("两台底座的朝向矛盾，请核对左右话题与棋盘方向")
    z *= np.sign(left[2, 2])
    x = right[:3, 3] - left[:3, 3]
    x[2] = 0
    if np.linalg.norm(x) < 1:
        raise ValueError("底座中心无法区分，请核对两臂绑定")
    x /= np.linalg.norm(x)
    center = (left[:3, 3] + right[:3, 3]) / 2
    return np.linalg.inv(rigid(np.column_stack((x, np.cross(z, x), z)), center))


def solve(samples, cameras, front_pixels, width_mm, mounts=None):
    bases, wrists, errors = {}, {}, {}
    for side in ARMS:
        mount = np.array(mounts[side]) if mounts else None
        bases[side], wrists[side], errors[side] = hand_eye(samples[side], mount)
    world_board = world_frame(*bases.values())
    front = board_pose(front_pixels, cameras["front"], width_mm)
    return {
        "width_mm": width_mm,
        "cameras": cameras.copy(),
        "holdout": errors,
        "base_spacing_mm": float(np.linalg.norm(bases["left"][:3, 3] - bases["right"][:3, 3])),
        "world_from_front": (world_board @ np.linalg.inv(front)).tolist(),
        "world_from_board": world_board.tolist(),
        "world_from_base": {s: (world_board @ bases[s]).tolist() for s in ARMS},
        "link6_from_camera": {s: wrists[s].tolist() for s in ARMS},
    }
