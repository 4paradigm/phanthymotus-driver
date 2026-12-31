"""Stationary chessboard, moving PiPER wrist. Transforms map columns, in mm."""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .kinematics import fk


def rigid(value):
    t = np.asarray(value, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0, 0, 0, 1]) or
            not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(t[:3, :3]), 1)):
        raise ValueError("INVALID_WRIST_TRANSFORM")
    return t


def transform(rotation, translation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(translation).reshape(3)
    return rigid(t)


def base_link6(joints_deg):
    angles = np.radians(joints_deg)
    if angles.shape != (6,) or not np.isfinite(angles).all():
        raise ValueError("INVALID_JOINT_FEEDBACK")
    points, rotations = fk(angles)
    return transform(rotations[-1], points[-1])


def board_points(square_mm):
    if not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("INVALID_SQUARE_SIZE")
    grid = np.zeros((54, 3), np.float32)
    grid[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * square_mm
    return grid


def fit(links, targets):
    """Solve base_T_link6 * link6_T_camera * camera_T_board = constant."""
    axes = np.array([cv2.Rodrigues(t[:3, :3] @ links[0][:3, :3].T)[0].ravel() for t in links])
    if np.linalg.svd(axes, compute_uv=False)[1] < 0.3:
        raise ValueError("NEED_ROTATIONS_ABOUT_DIFFERENT_AXES")
    r, t = cv2.calibrateHandEye(
        [a[:3, :3] for a in links], [a[:3, 3] for a in links],
        [b[:3, :3] for b in targets], [b[:3, 3] for b in targets],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    return transform(r, t)


def refine(initial, links, targets, uv, obj, k, d):
    """Jointly refine two rigid poses using all training corners, keeping validation poses unseen."""
    def pack(t):
        return np.r_[cv2.Rodrigues(t[:3, :3])[0].ravel(), t[:3, 3]]

    def unpack(q):
        return transform(cv2.Rodrigues(q[:3])[0], q[3:])

    def errors(q):
        x, board = unpack(q[:6]), unpack(q[6:])
        residual = []
        for link, target, pixels in zip(links, targets, uv, strict=True):
            view = np.linalg.inv(link @ x) @ board
            points = cv2.projectPoints(obj, cv2.Rodrigues(view[:3, :3])[0], view[:3, 3], k, d)[0]
            # Convert pixel residuals to transverse mm, so near poses do not dominate.
            residual.append((points.reshape(-1, 2) - pixels) * target[2, 3] / k[0, 0])
        return np.concatenate(residual).ravel()

    obj = obj.astype(float)
    q = np.r_[pack(initial), pack(links[0] @ initial @ targets[0])]
    for _ in range(8):
        e = errors(q)
        jac = np.column_stack([(errors(q + h) - e) / 1e-6 for h in np.eye(12) * 1e-6])
        step, _, rank, _ = np.linalg.lstsq(jac, e, rcond=None)
        if rank < 12:
            raise ValueError("DEGENERATE_HAND_EYE_POSES")
        if np.linalg.norm(step) < 1e-6 or np.linalg.norm(errors(q - step)) >= np.linalg.norm(e):
            break
        q -= step
    return unpack(q[:6])


def solve(samples, square_mm):
    if len(samples) < 12:
        raise ValueError("NEED_AT_LEAST_12_POSES")
    identities = {(s["arm"], s["can"], s["serial"]) for s in samples}
    if len(identities) != 1:
        raise ValueError("MIXED_WRIST_SAMPLES")
    side, bus, serial = identities.pop()
    obj = board_points(square_mm)
    uv = [np.asarray(s["uv"], np.float32).reshape(54, 2) for s in samples]
    links = [base_link6(s["q"]) for s in samples]
    # Keep every fourth pose out of both the lens fit and the hand-eye solve.
    train = [i for i in range(len(samples)) if i % 4 != 3]
    rms, k, d, _, _ = cv2.calibrateCamera(
        [obj] * len(train), [uv[i] for i in train], (640, 480), None, None,
        flags=cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
    )
    if not np.isfinite(rms) or rms > 1 or not np.isfinite(d).all():
        raise ValueError("POOR_RGB_CALIBRATION")
    targets = []
    for pixels in uv:
        ok, rot, pos = cv2.solvePnP(obj, pixels, k, d)
        if not ok or pos[2, 0] <= 0:
            raise ValueError("INVALID_BOARD_POSE")
        targets.append(transform(cv2.Rodrigues(rot)[0], pos))
    a, b = [links[i] for i in train], [targets[i] for i in train]
    x = refine(fit(a, b), a, b, [uv[i] for i in train], obj, k, d)
    boards = np.array([a @ x @ b for a, b in zip(links, targets, strict=True)])
    center = np.r_[obj.mean(0), 1]
    xyz = (boards @ center)[:, :3]
    delta = np.linalg.norm(xyz - np.median(xyz[train], axis=0), axis=1)
    ref = np.mean(boards[train, :3, :3], axis=0)
    u, _, vt = np.linalg.svd(ref)
    angles = np.degrees([np.linalg.norm(cv2.Rodrigues(b[:3, :3] @ (u @ vt).T)[0]) for b in boards])
    key = hashlib.sha256(json.dumps([samples, square_mm], sort_keys=True).encode()).hexdigest()[:16]
    return dict(calibration_id=key, arm=side, can=bus, serial=serial, link6_from_camera=x.tolist(), K=k.tolist(),
                D=d.ravel().tolist(), square_mm=square_mm, poses=len(samples), rms_px=rms,
                max_mm=float(delta.max()), max_deg=float(angles.max()),
                held_out_mm=delta[3::4].tolist(), held_out_deg=angles[3::4].tolist())


def validate(profile, side, bus, serial):
    if (profile["arm"], profile["can"], profile["serial"]) != (side, bus, serial):
        raise ValueError("WRIST_IDENTITY_MISMATCH")
    if not (profile["poses"] >= 12 and 0 <= profile["rms_px"] <= 1 and
            0 <= profile["max_mm"] <= 10 and 0 <= profile["max_deg"] <= 3):
        raise ValueError("WRIST_CALIBRATION_RESIDUAL_TOO_HIGH")
    return rigid(profile["link6_from_camera"])


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path)
    parser.add_argument("--square-mm", required=True, type=float)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = solve([json.loads(line) for line in args.samples.read_text().splitlines()], args.square_mm)
    text = json.dumps(result, indent=2, allow_nan=False)
    print(text)
    validate(result, result["arm"], result["can"], result["serial"])
    if args.output:
        with args.output.open("x") as out:
            out.write(text + "\n")
