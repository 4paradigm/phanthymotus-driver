"""PiPER FK, constrained differential IK and modeled tip boundaries (no ROS or SDK).

Use the six-joint URDF chain with NumPy to avoid adding ArmChain's
Pinocchio dependency to the PiPER image. Reuse user_motion rotations.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from agilex.piper.user_motion import rotation

CROSS_TRACK_M = 0.0005       # 0.5 mm modeled cross-track cap (estimated above 0.001 deg SDK rounding at 0.54 m reach)
SINGULARITY_SIGMA_MIN = 0.035
DAMPING = 0.025              # Base DLS damping; increases adaptively near singularities
MAX_STEP_RAD = 0.05          # Direction-preserving per-step joint clamp (~2.86 deg)
POS_PRIORITY_WEIGHT = np.array([1.0, 1.0, 1.0, 0.15, 0.15, 0.15], dtype=float)
MAX_CONSTRAINED_POS_ERR_M = 0.0015  # 1.5 mm modeled per-tick translation residual cap under active-set joint locking
MAX_ORIENT_TIP_SPEED_M_S = 0.20  # Fingertip sweep cap during wrist-anchored orientation priority
ORIENT_WRIST_WEIGHT = 1.0
ORIENT_LIMIT_WRIST_WEIGHT = 0.25
ORIENT_DAMPING = 0.15
SHOULDER_Z_M = 0.123         # joint1 Z origin from piper_description.urdf
TIP_OFFSET_Z_M = 0.1358      # URDF link6/gripper_base -> joint7/joint8 origin (not calibrated TCP; verify per tool)
WORKSPACE_GUARDS = frozenset(('floor_guard', 'base_guard', 'reach_guard'))
URDF_PATH = Path(__file__).with_name('resource') / 'upstream' / 'piper_description.urdf'


def _rot_axis(axis, angle):
    norm = float(np.linalg.norm(axis))
    a = axis / (norm or 1.0)
    c, s = math.cos(angle), math.sin(angle)
    skew = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return np.eye(3) + s * skew + (1.0 - c) * (skew @ skew)


def _exp_so3(rotvec):
    angle = float(np.linalg.norm(rotvec))
    return np.eye(3) if angle < 1e-12 else _rot_axis(rotvec / angle, angle)


def _log_so3(rot):
    tr = max(-1.0, min(1.0, (float(np.trace(rot)) - 1.0) * 0.5))
    theta = math.acos(tr)
    vec = np.array([rot[2, 1] - rot[1, 2], rot[0, 2] - rot[2, 0], rot[1, 0] - rot[0, 1]], dtype=float)
    return 0.5 * vec if theta < 1e-7 else (theta / (2.0 * math.sin(theta))) * vec


def line_origin(pos, target, direction):
    """Keep the lateral reference, but drop residuals left by a direction change."""
    reference = target + direction * ((pos - target) @ direction)
    return pos.copy() if np.linalg.norm(pos - reference) > CROSS_TRACK_M else reference


def _progress_direction(delta, velocity, dt):
    """Allow only forward progress, bounded speed and small off-axis error."""
    speed = np.linalg.norm(velocity)
    if not math.isfinite(speed) or speed == 0 or dt <= 0:
        return None
    direction = np.asarray(velocity) / speed
    travel = float(delta @ direction)
    if 0 < travel <= speed * dt + 1e-5 and np.linalg.norm(delta - travel * direction) <= .25 * travel:
        return direction
    return None


def path_reference(start, tip, reference, velocity, dt):
    """Project onto the requested line, never onto the previous off-line tip."""
    direction = _progress_direction(tip - start, velocity, dt)
    if direction is None:
        return None
    projected = reference + direction * ((tip - reference) @ direction)
    return projected if np.linalg.norm(tip - projected) <= CROSS_TRACK_M else None


def follows_pivot(pivot, tip, before, after, angular, dt, tool_tilt=False):
    """Rotation must follow the guarded axis and keep the tip pivot (or sweep cap for tool_tilt)."""
    if dt <= 0:
        return False
    max_shift = MAX_ORIENT_TIP_SPEED_M_S * dt + 5e-4 if tool_tilt else CROSS_TRACK_M
    if np.linalg.norm(tip - pivot) > max_shift:
        return False
    delta = _log_so3(after @ before.T)
    if not tool_tilt:
        return _progress_direction(delta, angular, dt) is not None
    speed = float(np.linalg.norm(angular))
    if not math.isfinite(speed) or speed == 0:
        return False
    direction = np.asarray(angular, dtype=float) / speed
    travel = float(delta @ direction)
    # 5e-5 rad (~0.0029 deg) covers 6-axis 0.001 deg SDK millidegree quantization.
    return (0 < travel <= speed * dt + 5e-5
            and float(np.linalg.norm(delta - travel * direction)) <= .25 * travel + 3e-5)


def workspace_margins(pos, *, z_min_m, r_min_m, r_max_m, base_top_m=None):
    """Signed tip margins, not collision distances. A capped base includes its top."""
    radial = math.hypot(*pos[:2]) - r_min_m
    margins = {'floor_guard': float(pos[2]) - z_min_m,
               'base_guard': radial if base_top_m is None else max(radial, float(pos[2]) - base_top_m)}
    if r_max_m is not None:
        margins['reach_guard'] = r_max_m - math.dist(pos, (0, 0, SHOULDER_Z_M))
    return margins


def workspace_violation(before, after):
    # Allow recovery from an initial violation, never deepen it.
    return next((key for key, value in after.items() if value < min(0., before[key]) - 1e-10), None)


def _tangent_correction(violation, pos, delta, jac, velocity):
    """Cancel small inward FK residuals only for a tangential request."""
    if violation == 'floor_guard':
        normal = np.array([0., 0., 1.])
    elif violation == 'base_guard':
        normal = np.array([*pos[:2], 0.])
    else:
        normal = np.array([0., 0., SHOULDER_Z_M]) - pos
    length = np.linalg.norm(normal)
    if length < 1e-6:
        return None
    normal /= length
    if abs(normal @ velocity) > 1e-9:
        return None
    gradient = normal @ jac[:3]
    norm_sq = gradient @ gradient
    if norm_sq < 1e-10:
        return None
    # 20 um estimated FK tangent rounding margin; final rounded FK is checked separately.
    return gradient * ((2e-5 - normal @ delta) / norm_sq)


def _guard_workspace(pos, twist, dt, *, z_min_m, r_min_m, r_max_m, base_top_m=None):
    """One-way velocity projection against floor, base cylinder, and reach sphere."""
    v = np.array(twist[:3], dtype=float)
    w = np.array(twist[3:], dtype=float)
    guards = []

    if pos[2] + dt * v[2] <= z_min_m and v[2] < 0.0:
        v[2] = 0.0
        guards.append('floor_guard')

    xy = pos[:2]
    r_xy = float(np.linalg.norm(xy))
    if (base_top_m is not None and pos[2] + dt * v[2] <= base_top_m
            and r_xy <= r_min_m and v[2] < 0):
        v[2] = 0.
        guards.append('base_guard')
    below_cap = base_top_m is None or min(pos[2], pos[2] + dt * v[2]) < base_top_m - 1e-6
    if below_cap and r_xy > 1e-6:
        radial = xy / r_xy
        inward = float(np.dot(v[:2], radial))
        if inward < 0.0 and r_xy + dt * inward <= r_min_m:
            v[:2] -= inward * radial
            if 'base_guard' not in guards:
                guards.append('base_guard')

    rel = pos - np.array([0.0, 0.0, SHOULDER_Z_M])
    r_reach = float(np.linalg.norm(rel))
    if r_max_m is not None and r_reach > 1e-6 and np.linalg.norm(rel + dt * v) >= r_max_m:
        outward_dir = rel / r_reach
        outward = float(np.dot(v, outward_dir))
        if outward > 0.0:
            v -= outward * outward_dir
            guards.append('reach_guard')

    # A nearly normal push must not turn into a sideways crawl along the wall.
    if guards and np.linalg.norm(v) < 0.1 * np.linalg.norm(twist[:3]):
        v.fill(0.)
    return tuple(float(x) for x in (*v, *w)), guards


def _soft_bounds_rad(bounds_deg, margin_deg):
    soft = []
    for lo, hi in bounds_deg:
        margin = min(margin_deg, max(0.0, (hi - lo) / 4.0))
        soft.append((lo + margin, hi - margin))
    return np.radians([lo for lo, _ in soft]), np.radians([hi for _, hi in soft])


class _PiperKinematics:
    """Pure-NumPy 6-axis FK and damped least-squares differential IK from the official URDF."""

    def __init__(self, urdf_path=URDF_PATH, *, tip_offset_z_m=TIP_OFFSET_Z_M):
        root = ET.parse(urdf_path).getroot()
        joints = {j.attrib['name']: j for j in root.findall('joint')}
        self._chain = []
        for idx in range(1, 7):
            joint = joints[f'joint{idx}']
            origin = joint.find('origin')
            axis = joint.find('axis')
            xyz = np.fromstring(origin.attrib.get('xyz', '0 0 0'), sep=' ') if origin is not None else np.zeros(3)
            rpy = [float(v) for v in (origin.attrib.get('rpy', '0 0 0').split() if origin is not None else (0, 0, 0))]
            ax = np.fromstring(axis.attrib.get('xyz', '0 0 1'), sep=' ') if axis is not None else np.array([0., 0., 1.])
            tf = np.eye(4)
            tf[:3, :3] = np.asarray(rotation(tuple(math.degrees(v) for v in rpy)), dtype=float)
            tf[:3, 3] = xyz
            self._chain.append((tf, ax))
        self._tip = np.eye(4)
        self._tip[:3, 3] = (0.0, 0.0, float(tip_offset_z_m))

    def _fk_chain(self, q_rad):
        transform = np.eye(4)
        origins = np.empty((6, 3))
        jac_rot = np.empty((3, 6))
        rot = np.eye(4)
        for i, ((tf, axis), angle) in enumerate(zip(self._chain, q_rad, strict=True)):
            transform = transform @ tf
            origins[i] = transform[:3, 3]
            jac_rot[:, i] = transform[:3, :3] @ axis
            rot[:3, :3] = _rot_axis(axis, float(angle))
            transform = transform @ rot
        return transform @ self._tip, origins, jac_rot

    def fk_and_jacobian(self, q_rad):
        tip, origins, jac_rot = self._fk_chain(q_rad)
        pos = tip[:3, 3]
        jac = np.empty((6, 6))
        jac[3:] = jac_rot
        jac[:3] = np.cross(jac_rot.T, pos - origins).T
        return pos, tip[:3, :3], jac

    def _fk_wrist_and_tip(self, q_rad):
        tip, origins, jac_rot = self._fk_chain(q_rad)
        p_wrist = origins[4].copy()
        j_wrist = np.zeros((3, 6), dtype=float)
        for i in range(4):
            j_wrist[:, i] = np.cross(jac_rot[:, i], p_wrist - origins[i])
        return tip[:3, 3], tip[:3, :3], p_wrist, j_wrist, jac_rot

    def _step_orient(self, q_rad, twist, dt, lo_rad, hi_rad, p0, r0, sigma_min, workspace, *,
                     max_step_rad=MAX_STEP_RAD):
        """Wrist-anchored orientation-priority DLS step for right-stick arm tilt."""
        step_cap = max(1e-6, min(MAX_STEP_RAD, float(max_step_rad)))
        _, _, w0, jw0, jr0 = self._fk_wrist_and_tip(q_rad)
        margins = workspace_margins(p0, **workspace)
        req_w = np.asarray(twist[3:], dtype=float)
        req_norm = float(np.linalg.norm(req_w))
        lam_sq = ORIENT_DAMPING * ORIENT_DAMPING
        last_guards, last_limited = [], []
        pivot_rejected = False
        for scale in (1.0, 0.5):
            ds = dt * scale
            guards = ['singularity_slowdown'] if sigma_min < SINGULARITY_SIGMA_MIN else []
            r_tgt = _exp_so3(req_w * ds) @ r0
            q_cur = q_rad.copy()
            limited_set = set()
            for it in range(3):
                if it == 0:
                    rc, wc, jw, jr = r0, w0, jw0, jr0
                else:
                    _, rc, wc, jw, jr = self._fk_wrist_and_tip(q_cur)
                ew = w0 - wc
                er = _log_so3(r_tgt @ rc.T)
                if float(np.linalg.norm(ew)) < 1e-4 and float(np.linalg.norm(er)) < 1e-5:
                    break
                free = np.ones(6, dtype=bool)
                dq = np.zeros(6, dtype=float)
                for _as in range(4):
                    idx = np.flatnonzero(free)
                    if len(idx) < 3:
                        dq = np.zeros(6, dtype=float)
                        break
                    ww = ORIENT_WRIST_WEIGHT if len(idx) == 6 else ORIENT_LIMIT_WRIST_WEIGHT
                    js = np.vstack((jw[:, idx] * ww, jr[:, idx]))
                    es = np.concatenate((ew * ww, er))
                    dq_sub = np.linalg.solve(js.T @ js + lam_sq * np.eye(len(idx)), js.T @ es)
                    dq = np.zeros(6, dtype=float)
                    dq[idx] = dq_sub
                    total = (q_cur + dq) - q_rad
                    largest = float(np.max(np.abs(total)))
                    if largest > step_cap:
                        dq = q_rad + total * (step_cap / largest) - q_cur
                    q_raw = q_cur + dq
                    viol = [int(i) for i in idx if q_raw[i] < lo_rad[i] - 1e-6 or q_raw[i] > hi_rad[i] + 1e-6]
                    if not viol:
                        break
                    for i in viol:
                        free[i] = False
                        limited_set.add(f'J{i + 1}')
                else:
                    dq = np.zeros(6, dtype=float)
                q_cur = np.clip(q_cur + dq, lo_rad, hi_rad)
            limited = sorted(limited_set)
            if limited:
                guards.append('joint_limit_guard')
            pn, rn, _, _, _ = self._fk_wrist_and_tip(q_cur)
            act_norm = float(np.linalg.norm(_log_so3(rn @ r0.T)))
            tip_shift = float(np.linalg.norm(pn - p0))
            shrink = 1.0
            if req_norm > 0.0 and act_norm > req_norm * ds:
                shrink = min(shrink, (req_norm * ds) / act_norm)
            if tip_shift > MAX_ORIENT_TIP_SPEED_M_S * ds:
                shrink = min(shrink, (MAX_ORIENT_TIP_SPEED_M_S * ds) / tip_shift)
            if shrink < 1.0:
                q_cur = np.clip(q_rad + (q_cur - q_rad) * shrink, lo_rad, hi_rad)
                pn, rn, _, _, _ = self._fk_wrist_and_tip(q_cur)
                act_norm = float(np.linalg.norm(_log_so3(rn @ r0.T)))
            violation = workspace_violation(margins, workspace_margins(pn, **workspace))
            if violation:
                if violation not in guards:
                    guards.append(violation)
                pivot_rejected = False
                last_guards, last_limited = guards, limited
                continue
            if follows_pivot(p0, pn, r0, rn, twist[3:], ds, True):
                applied = tuple(float(x * scale) for x in twist)
                return q_cur, pn, rn, pn.copy(), rn.copy(), applied, guards, limited, sigma_min
            pivot_rejected = act_norm > 1e-6
            last_guards, last_limited = guards, limited
        no_guard = not any(g != 'singularity_slowdown' for g in last_guards)
        if (pivot_rejected or no_guard) and 'path_guard' not in last_guards:
            last_guards.append('path_guard')
        return q_rad, p0, r0, p0.copy(), r0.copy(), (0.0,) * 6, last_guards, last_limited, sigma_min

    def step(self, q_rad, target_pos, target_rot, twist, dt, lo_rad, hi_rad, *,
             z_min_m, r_min_m, r_max_m, base_top_m=None, tool_tilt=False, max_step_rad=MAX_STEP_RAD):
        workspace = dict(z_min_m=z_min_m, r_min_m=r_min_m, r_max_m=r_max_m, base_top_m=base_top_m)
        pos, rot, jac = self.fk_and_jacobian(q_rad)
        sigma_min = float(np.linalg.svd(jac, compute_uv=False)[-1])
        velocity = np.asarray(twist[:3], dtype=float)
        speed = np.linalg.norm(velocity)
        if dt <= 0 or not any(twist):
            return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, [], [], sigma_min

        # Outside a soft margin, hold or retreat from this tick's starting target.
        # Never snap back across the margin. SDK/deployment bounds remain independent.
        lo_rad = np.minimum(lo_rad, q_rad)
        hi_rad = np.maximum(hi_rad, q_rad)
        if not speed and tool_tilt:
            return self._step_orient(q_rad, twist, dt, lo_rad, hi_rad, pos, rot, sigma_min, workspace,
                                     max_step_rad=max_step_rad)

        # A rotation-only command keeps its original pivot, even on a rejected tick.
        reference = line_origin(pos, target_pos, velocity / speed) if speed else target_pos
        extra = {'max_step_rad': max_step_rad} if max_step_rad != MAX_STEP_RAD else {}
        for scale in (1., .5):
            # Retry rotation locally if returning to the exact pivot would deepen
            # a boundary violation. Both candidates are checked against the original pivot.
            origin = pos if not speed and scale < 1 else reference
            result = self._step(q_rad, origin, target_rot if speed else rot, twist, dt * scale, lo_rad, hi_rad,
                                pos, rot, jac, sigma_min, workspace, **extra)
            q, tip, rotation, _, goal_rot, applied, guards, limited, _ = result
            ws_guarded = any(g in WORKSPACE_GUARDS for g in guards)
            if any(applied[:3]):
                path_ref = pos if ws_guarded else reference
                projected = path_reference(pos, tip, path_ref, applied[:3], dt * scale)
            elif not speed and follows_pivot(reference, tip, rot, rotation, applied[3:], dt * scale):
                projected, goal_rot = reference, rotation
            elif ws_guarded and speed:
                return q_rad, pos, rot, reference, rot.copy(), (0.0,) * 6, guards, limited, sigma_min
            else:
                continue
            if projected is not None:
                return (q, tip, rotation, projected, goal_rot, tuple(x * scale for x in applied),
                        guards, limited, sigma_min)
        if any(applied) or not any(g != 'singularity_slowdown' for g in guards):
            guards.append('path_guard')
        return q_rad, pos, rot, reference, rot.copy(), (0.0,) * 6, guards, limited, sigma_min

    def _step(self, q_rad, target_pos, target_rot, twist, dt, lo_rad, hi_rad,
              pos, rot, jac, sigma_min, workspace, *, max_step_rad=MAX_STEP_RAD):
        base_top_m, r_min_m = workspace['base_top_m'], workspace['r_min_m']
        step_cap = max(1e-6, min(MAX_STEP_RAD, float(max_step_rad)))
        guarded_twist, guards = _guard_workspace(pos, twist, dt, **workspace)
        lam = DAMPING
        if sigma_min < SINGULARITY_SIGMA_MIN:
            # Increase damping continuously as the smallest singular value falls.
            lam = DAMPING + (SINGULARITY_SIGMA_MIN - sigma_min) * 0.8
            guards.append('singularity_slowdown')
        if dt <= 0.0 or not any(guarded_twist):
            return q_rad, pos, rot, pos.copy(), rot.copy(), guarded_twist, guards, [], sigma_min
        # Sync target on workspace boundaries so no windup accumulates against blocked axes.
        margins = workspace_margins(pos, **workspace)
        if any(g in margins for g in guards):
            target_pos, target_rot = pos.copy(), rot.copy()
        next_tgt_pos = target_pos + np.asarray(guarded_twist[:3], dtype=float) * dt
        next_tgt_rot = _exp_so3(np.asarray(guarded_twist[3:], dtype=float) * dt) @ target_rot

        # Weight position in the mixed metre/radian residual. A pivot has
        # zero requested translation; prioritize it over angular travel.
        pure_rot = not any(guarded_twist[:3])
        position_weight = 40 if pure_rot else 10
        q_cur, limited = self._solve(q_rad, next_tgt_pos, next_tgt_rot, lo_rad, hi_rad, lam, position_weight,
                                     max_step_rad=step_cap)
        new_pos, new_rot, _ = self.fk_and_jacobian(q_cur)
        if limited:
            guards.append('joint_limit_guard')
            if np.linalg.norm(next_tgt_pos - new_pos) > MAX_CONSTRAINED_POS_ERR_M:
                # Retry once at half speed from the current pose, without accumulated error.
                v = np.asarray(guarded_twist[:3]) * (dt / 2)
                w = np.asarray(guarded_twist[3:]) * (dt / 2)
                next_tgt_pos, next_tgt_rot = target_pos + v, _exp_so3(w) @ rot
                q_cur, retry_limits = self._solve(q_rad, next_tgt_pos, next_tgt_rot, lo_rad, hi_rad, lam, position_weight,
                                                  max_step_rad=step_cap)
                limited = sorted(set(limited).union(retry_limits))
                new_pos, new_rot, _ = self.fk_and_jacobian(q_cur)
                if (np.linalg.norm(next_tgt_pos - new_pos) > MAX_CONSTRAINED_POS_ERR_M
                        or (v.any() and np.dot(new_pos - pos, v) <= 0)
                        or (w.any() and np.dot(_log_so3(new_rot @ rot.T), w) <= 0)):
                    return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
                guarded_twist = tuple(x * .5 for x in guarded_twist)
                next_tgt_pos = new_pos.copy()
            elif pure_rot and (np.dot(_log_so3(new_rot @ rot.T), guarded_twist[3:])
                               <= 1e-9 * np.linalg.norm(guarded_twist[3:])):
                return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
            # Do not integrate wrist error while yielding at a joint limit.
            next_tgt_rot = new_rot.copy()
        elif any(guarded_twist[:3]) and any(guarded_twist[3:]):
            # Sync orientation target during combined motion so damped wrist lag cannot wind up.
            next_tgt_rot = new_rot.copy()

        # Validate FK rather than relying solely on the commanded velocity.
        violation = workspace_violation(margins, workspace_margins(new_pos, **workspace))
        if violation:
            if violation not in guards:
                guards.append(violation)
            normal_guard = violation
            if (violation == 'base_guard' and base_top_m is not None
                    and pos[2] - base_top_m > math.hypot(*pos[:2]) - r_min_m):
                normal_guard = 'floor_guard'  # top face, not the cylindrical side
            correction = _tangent_correction(normal_guard, pos, new_pos - pos, jac, guarded_twist[:3])
            if correction is not None and np.linalg.norm(correction) <= .1 * np.linalg.norm(q_cur - q_rad):
                candidate = q_cur + correction
                if (np.all(candidate >= lo_rad) and np.all(candidate <= hi_rad)
                        and np.max(np.abs(candidate - q_rad)) <= step_cap):
                    p, r, _ = self.fk_and_jacobian(candidate)
                    if (not workspace_violation(margins, workspace_margins(p, **workspace))
                            and np.linalg.norm(p - next_tgt_pos) <= MAX_CONSTRAINED_POS_ERR_M
                            and np.dot(p - pos, guarded_twist[:3]) >= 0):
                        return candidate, p, r, p.copy(), r.copy(), guarded_twist, guards, limited, sigma_min
            return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
        # Discard unsatisfied motion instead of accumulating it through a reversal.
        if np.linalg.norm(next_tgt_pos - new_pos) > MAX_CONSTRAINED_POS_ERR_M:
            guards.append('ik_residual')
            return q_rad, pos, rot, pos.copy(), rot.copy(), (0.0,) * 6, guards, limited, sigma_min
        return q_cur, new_pos, new_rot, next_tgt_pos, next_tgt_rot, guarded_twist, guards, limited, sigma_min

    def _solve(self, q_rad, next_tgt_pos, next_tgt_rot, lo_rad, hi_rad, lam, position_weight, *,
               max_step_rad=MAX_STEP_RAD):
        step_cap = max(1e-6, min(MAX_STEP_RAD, float(max_step_rad)))
        tolerance = 1e-8 if position_weight > 1 else 1e-4
        q_cur = q_rad.copy()
        limited_set = set()
        for _ in range(3):
            p_cur, r_cur, j_cur = self.fk_and_jacobian(q_cur)
            err = np.concatenate((next_tgt_pos - p_cur, _log_so3(next_tgt_rot @ r_cur.T)))
            if float(np.linalg.norm(err[:3])) < tolerance and float(np.linalg.norm(err[3:])) < 1e-3:
                break
            free = np.ones(6, dtype=bool)
            dq = np.zeros(6, dtype=float)
            # Active-set projection: lock limit-bound joints and solve position-priority over remaining joints.
            for _as in range(4):
                idx = np.flatnonzero(free)
                if len(idx) < 3:
                    dq = np.zeros(6, dtype=float)
                    break
                j_sub = j_cur[:, idx]
                if len(idx) < 6 and position_weight < 40:
                    j_w = j_sub * POS_PRIORITY_WEIGHT[:, None]
                    e_w = err * POS_PRIORITY_WEIGHT
                else:
                    j_w = j_sub
                    e_w = err
                if position_weight > 1:
                    j_w = j_w.copy()
                    e_w = e_w.copy()
                    j_w[:3] *= position_weight
                    e_w[:3] *= position_weight
                dq_sub = j_w.T @ np.linalg.solve(j_w @ j_w.T + (lam * lam) * np.eye(6), e_w)
                dq = np.zeros(6, dtype=float)
                dq[idx] = dq_sub
                if step_cap < MAX_STEP_RAD:
                    total = (q_cur + dq) - q_rad
                    largest = float(np.max(np.abs(total)))
                    if largest > step_cap:
                        dq = q_rad + total * (step_cap / largest) - q_cur
                else:
                    largest = float(np.max(np.abs(dq)))
                    if largest > MAX_STEP_RAD:
                        dq *= MAX_STEP_RAD / largest
                q_raw = q_cur + dq
                viol = [int(i) for i in idx if q_raw[i] < lo_rad[i] - 1e-6 or q_raw[i] > hi_rad[i] + 1e-6]
                if not viol:
                    break
                for i in viol:
                    free[i] = False
                    limited_set.add(f'J{i + 1}')
            else:
                dq = np.zeros(6, dtype=float)
            q_cur = np.clip(q_cur + dq, lo_rad, hi_rad)

        return q_cur, sorted(limited_set)
