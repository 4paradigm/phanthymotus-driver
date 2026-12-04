"""MuJoCo physics and rendering, isolated from the control bridge."""
from __future__ import annotations

import argparse
import base64
import binascii
from ctypes import cast, c_void_p
from io import BytesIO
import math
import os
import random
import time
from uuid import uuid4
import zlib

import numpy as np

from .ipc import validate_reset

# Same margin-adjusted limits as franka/fr3/servo.py; no hardware imports.
LOWER = tuple(q + .01 for q in (-2.9007, -1.8361, -2.9007, -3.077, -2.8763, .4398, -3.0508))
UPPER = tuple(q - .01 for q in (2.9007, 1.8361, 2.9007, -.1169, 2.8763, 4.6216, 3.0508))
ARM = tuple(f'fr3_joint{i}' for i in range(1, 8))
FINGERS = ('hand_finger_joint1', 'hand_finger_joint2')
HAND_OPEN = .08
GRASP_ON, GRASP_OFF = .35, .15
OBS_Q = tuple(math.radians(x) for x in (42.22, 17.33, -33.17, -143.85, -115.56, 138.58, 26.82))
PINCH_LOCAL = (0., 0., .1034)


def _unit(vector):
    norm = np.linalg.norm(vector)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError('Degenerate projection direction')
    return vector / norm


def _bounded(value, limit):
    return type(value) in (int, float) and -limit <= value <= limit


def _pair(values, limit):
    if not isinstance(values, (tuple, list)) or len(values) != 2 or not all(
            _bounded(value, limit) for value in values):
        raise ValueError(f'Expected two coordinates within ±{limit}')
    return values


def _require_egl():
    if os.environ.get('MUJOCO_GL') != 'egl':
        raise RuntimeError('Production FR3 simulation requires MUJOCO_GL=egl and NVIDIA EGL')


def _nvidia_renderer(mj, model, width, height):
    renderer = mj.Renderer(model, width=width, height=height)
    try:
        from mujoco.egl import GLContext
        context = renderer._gl_context
        if not isinstance(context, GLContext):
            raise RuntimeError('Classic MuJoCo Renderer did not create an EGL context')
        context.make_current()
        from OpenGL import EGL, GL
        expected = cast(context._context, c_void_p).value
        if not expected or cast(EGL.eglGetCurrentContext(), c_void_p).value != expected:
            raise RuntimeError('Classic MuJoCo EGL context is not current')
        egl_vendor = EGL.eglQueryString(EGL.eglGetCurrentDisplay(), EGL.EGL_VENDOR)
        gl_vendor = GL.glGetString(GL.GL_VENDOR)
        if not all(b'NVIDIA' in (vendor or b'').upper() for vendor in (egl_vendor, gl_vendor)):
            raise RuntimeError(f'Expected NVIDIA EGL/GL, got {egl_vendor!r}/{gl_vendor!r}')
        gl_renderer = (GL.glGetString(GL.GL_RENDERER) or b'').strip().lower()
        if not gl_renderer or any(name in gl_renderer for name in (
                b'llvmpipe', b'softpipe', b'swrast', b'swiftshader', b'software', b'lavapipe')):
            raise RuntimeError(f'Expected a hardware GL renderer, got {gl_renderer!r}')
        return renderer
    except BaseException:
        renderer.close()
        raise


def _closure(width):
    return max(0., min(1., 1. - width / HAND_OPEN))


def _load_model(mj, scene_path, top_camera, wrist_camera, width, height):
    spec = mj.MjSpec.from_file(str(scene_path))
    # Match FCI gravity compensation without compensating separate scene objects.
    bodies = [joint.parent for name in (*ARM, *FINGERS) if (joint := spec.joint(name)) is not None]
    while bodies:
        body = bodies.pop()
        body.gravcomp = 1.0
        bodies.extend(body.bodies)
    if top_camera == 'top' and spec.camera('top') is None:
        spec.worldbody.add_camera(name='top', pos=(0, .111, .915),
                                  xyaxes=(1, 0, 0, 0, .995227, .097583), fovy=43.38)
    if wrist_camera == 'wrist' and spec.camera('wrist') is None:
        hand = spec.body('hand_hand')
        if hand is None:
            raise ValueError('Missing hand_hand body for the default wrist camera')
        hand.add_camera(name='wrist', pos=(.06264, -.00702, .03804),
                        xyaxes=(-.02477, .99968, .00454, .89490, .02015, .44582), fovy=43.42)
    spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, width)
    spec.visual.global_.offheight = max(spec.visual.global_.offheight, height)
    return spec.compile()


class Engine:
    def __init__(self, scene_path, *, top_camera='top', wrist_camera='wrist', width=640, height=480,
                 renderer_factory=None, now_mono=time.monotonic, now_epoch_ns=time.time_ns):
        # Test code must explicitly inject a renderer; the CLI cannot bypass this gate.
        if renderer_factory is None:
            _require_egl()
        if any(type(n) is not int or n <= 0 for n in (width, height)) or top_camera == wrist_camera:
            raise ValueError('Expected positive image dimensions and two cameras')
        import mujoco as mj
        self.mj = mj
        self.model = m = _load_model(mj, scene_path, top_camera, wrist_camera, width, height)
        self.data = mj.MjData(m)
        self.width, self.height = width, height
        self.hand_body = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'hand_hand')
        self.objects = {name: bid for name in ('pingpong_ball', 'cardboard_box')
                        if (bid := mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, name)) >= 0}
        self._now_mono, self._now_epoch_ns = now_mono, now_epoch_ns
        self.clock_mode = 'realtime'
        self.stamp_ns = 0
        self.cameras = {'top': top_camera, 'wrist': wrist_camera}
        for camera in self.cameras.values():
            self._id(mj.mjtObj.mjOBJ_CAMERA, camera)
        arm_joint = [self._id(mj.mjtObj.mjOBJ_JOINT, j) for j in ARM]
        finger_joint = [self._id(mj.mjtObj.mjOBJ_JOINT, j) for j in FINGERS]
        for j, lo, hi in zip(arm_joint, LOWER, UPPER):
            if (m.jnt_type[j] != mj.mjtJoint.mjJNT_HINGE or not m.jnt_limited[j]
                    or m.jnt_range[j, 0] > lo or m.jnt_range[j, 1] < hi):
                raise ValueError('Scene arm joints must implement the FR3 limits')
        for j in finger_joint:
            if (m.jnt_type[j] != mj.mjtJoint.mjJNT_SLIDE or not m.jnt_limited[j]
                    or abs(m.jnt_range[j, 0]) > 1e-6 or abs(m.jnt_range[j, 1] - .04) > 1e-6):
                raise ValueError('Expected calibrated 0–0.04 m opening on each finger slide joint')
        self.qpos = [int(m.jnt_qposadr[j]) for j in arm_joint]
        self.qvel = [int(m.jnt_dofadr[j]) for j in arm_joint]
        self.finger_qpos = [int(m.jnt_qposadr[j]) for j in finger_joint]
        self.finger_bodies = set(m.jnt_bodyid[finger_joint])
        self.arm_ctrl = [self._position_actuator(j, lo, hi) for j, lo, hi in zip(arm_joint, LOWER, UPPER)]
        hand_actuators = [self._joint_actuators(j) for j in finger_joint]
        if all(hand_actuators):
            self.hand_ctrl = [self._position_actuator(j, 0., .04) for j in finger_joint]
        elif not any(hand_actuators):
            # Menagerie Panda Hand couples the finger slides through a fixed tendon
            # and uses one general actuator (closed = ctrl min, open = ctrl max).
            hand_id = self._id(mj.mjtObj.mjOBJ_ACTUATOR, 'hand_actuator8')
            tendon = int(m.actuator_trnid[hand_id, 0])
            if m.actuator_trntype[hand_id] != mj.mjtTrn.mjTRN_TENDON or not m.actuator_ctrllimited[hand_id]:
                raise ValueError('Expected a bounded Panda Hand tendon actuator')
            start, count = int(m.tendon_adr[tendon]), int(m.tendon_num[tendon])
            if (count != 2 or any(m.wrap_type[i] != mj.mjtWrap.mjWRAP_JOINT for i in range(start, start + count))
                    or set(m.wrap_objid[start:start + count]) != set(finger_joint)):
                raise ValueError('Hand tendon must couple both finger joints')
            self.hand_ctrl = [hand_id]
        else:
            raise ValueError('Scene must actuate both fingers')
        self.home = self._id(mj.mjtObj.mjOBJ_KEY, 'home')
        self.renderer = None
        self.reset()
        self.renderer = (renderer_factory or _nvidia_renderer)(mj, m, width, height)

    def _id(self, kind, name):
        i = self.mj.mj_name2id(self.model, kind, name)
        if i < 0:
            raise ValueError(f'Missing required scene object: {name}')
        return i

    def _joint_actuators(self, joint):
        m = self.model
        return [i for i in range(m.nu) if m.actuator_trntype[i] == self.mj.mjtTrn.mjTRN_JOINT
                and m.actuator_trnid[i, 0] == joint]

    def _position_actuator(self, joint, lo, hi):
        m, mj = self.model, self.mj
        ids = self._joint_actuators(joint)
        if len(ids) != 1:
            raise ValueError('Each controlled joint needs one position actuator')
        i = ids[0]
        if (m.actuator_gear[i, 0] != 1 or m.actuator_gaintype[i] != mj.mjtGain.mjGAIN_FIXED
                or m.actuator_biastype[i] != mj.mjtBias.mjBIAS_AFFINE
                or m.actuator_gainprm[i, 0] <= 0
                or not math.isclose(m.actuator_biasprm[i, 1], -m.actuator_gainprm[i, 0])
                or (m.actuator_ctrllimited[i] and (m.actuator_ctrlrange[i, 0] > lo or m.actuator_ctrlrange[i, 1] < hi))):
            raise ValueError('Scene actuator must accept an in-range position setpoint')
        return i

    def _width(self):
        # Each prismatic joint measures travel from its calibrated closed position.
        return min(HAND_OPEN, max(0., float(sum(self.data.qpos[self.finger_qpos]))))

    def _is_grasped(self, width):
        return self.closed_target and _closure(width) >= GRASP_ON

    def _set_width(self, width):
        if len(self.hand_ctrl) == 2:
            self.data.ctrl[self.hand_ctrl] = width / 2
        else:
            i = self.hand_ctrl[0]
            lo, hi = self.model.actuator_ctrlrange[i]
            self.data.ctrl[i] = lo + (hi - lo) * width / HAND_OPEN

    def _sim_ns(self):
        return round(self.data.time * 1_000_000_000)

    def _tick(self):
        if self.clock_mode == 'realtime':
            now, dt = self._now_mono(), self.model.opt.timestep
            ticks = int((now - self._last_tick) / dt)
            if ticks > 0:
                # Don't replay a long pause (e.g. while no bridge is attached).
                self._last_tick += ticks * dt
                self.mj.mj_step(self.model, self.data, nstep=min(ticks, max(1, int(.1 / dt))))

    def reset(self, *, randomize=False, seed=None, ball_pos=None):
        validate_reset(randomize=randomize, seed=seed, ball_pos=ball_pos)
        joint = None
        if ball_pos is not None or randomize:
            jid = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_JOINT, 'pingpong_ball_joint')
            if jid < 0 or self.model.jnt_type[jid] != self.mj.mjtJoint.mjJNT_FREE:
                raise ValueError('Scene requires a free pingpong_ball_joint to set ball position')
            joint = self.model.joint(jid)
            if ball_pos is None:
                rng = random.Random(seed)
                ball_pos = (rng.uniform(.195, .305), rng.uniform(.320, .460))
        self._observation = None
        self.mj.mj_resetDataKeyframe(self.model, self.data, self.home)
        q = self.data.qpos[self.qpos]
        if not all(lo <= x <= hi for x, lo, hi in zip(q, LOWER, UPPER)):
            raise ValueError('Home keyframe is outside FR3 limits')
        self.data.ctrl[self.arm_ctrl] = q
        self.data.qpos[self.finger_qpos] = HAND_OPEN / 2
        self.closed_target = False
        self._set_width(HAND_OPEN)
        if joint is not None:
            pos, vel = int(joint.qposadr[0]), int(joint.dofadr[0])
            self.data.qpos[pos:pos+7] = [*ball_pos, .020, 1, 0, 0, 0]
            self.data.qvel[vel:vel+6] = 0.
        self.mj.mj_forward(self.model, self.data)
        self._last_tick = self._now_mono()
        result = {'clock_mode': self.clock_mode, 'sim_time_ns': self._sim_ns(),
                  'timestep_ns': round(self.model.opt.timestep * 1_000_000_000)}
        if self.objects:
            result['objects'] = {name: self.data.xpos[bid].tolist() for name, bid in self.objects.items()}
        return result

    def set_clock_mode(self, mode):
        if mode not in ('realtime', 'stepped'):
            raise ValueError('Expected realtime or stepped clock mode')
        if self.clock_mode != mode:
            self._tick()
            self.clock_mode = mode
            self._last_tick = self._now_mono()
        return {'clock_mode': mode, 'sim_time_ns': self._sim_ns(),
                'timestep_ns': round(self.model.opt.timestep * 1_000_000_000)}

    def apply_action(self, action):
        if action is not None and (not isinstance(action, list) or len(action) != 8
                or not all(type(x) in (float, int) and lo <= x <= hi
                           for x, lo, hi in zip(action, (*LOWER, 0.), (*UPPER, 1.)))):
            raise ValueError('Expected seven FR3 joint targets and closure within limits')
        self._tick()
        if action is None:
            self.data.ctrl[self.arm_ctrl] = self.data.qpos[self.qpos].clip(LOWER, UPPER)
            width = self._width()
            self.closed_target = self._is_grasped(width)
            if not self.closed_target:
                self._set_width(width)
        else:
            *q, closure = action
            self.data.ctrl[self.arm_ctrl] = q
            self.closed_target = closure > GRASP_OFF if self.closed_target else closure >= GRASP_ON
            self._set_width(0. if self.closed_target else HAND_OPEN)
        return {'applied': True}

    def step(self, steps=1):
        if self.clock_mode != 'stepped' or type(steps) is not int or not 1 <= steps <= 1000:
            raise ValueError('step requires stepped mode and 1–1000 ticks')
        self.mj.mj_step(self.model, self.data, nstep=steps)
        return {'sim_time_ns': self._sim_ns()}

    def read_obs(self):
        from PIL import Image
        self._tick()
        # mj_step integrates positions at the end of the step; refresh transforms
        # so the rendered views depict the same positions returned in q.
        self.mj.mj_forward(self.model, self.data)
        self.stamp_ns = max(self.stamp_ns + 1, self._now_epoch_ns())
        width = self._width()
        images = {}
        for name, camera in self.cameras.items():
            self.renderer.update_scene(self.data, camera=camera)
            buf = BytesIO()
            Image.fromarray(self.renderer.render()).save(buf, 'JPEG')
            images[name] = buf.getvalue()
        depth = self._render_depth()
        mm = np.rint(depth.astype(np.float64) * 1000.)
        mm[~np.isfinite(mm) | (mm < 1) | (mm > 65535)] = 0
        images['wrist_depth'] = zlib.compress(mm.astype('<u2').tobytes(), 1)
        obs = {'q': self.data.qpos[self.qpos].tolist(), 'dq': self.data.qvel[self.qvel].tolist(),
               'hand': {'width': width, 'closure': _closure(width),
                        'is_grasped': self._is_grasped(width)},
               'clock_mode': self.clock_mode, 'stamp_ns': self.stamp_ns, 'sim_time_ns': self._sim_ns(),
               'images': images}
        if self.objects:
            obs['objects'] = {name: self.data.xpos[bid].tolist() for name, bid in self.objects.items()}
            ball = self.objects.get('pingpong_ball')
            fingers = set()
            if ball is not None and self.closed_target:
                for contact in self.data.contact:
                    a, b = self.model.geom_bodyid[contact.geom]
                    if contact.dist <= 0 and ball in (a, b):
                        fingers.add(b if a == ball else a)
            obs['hand']['grasped_object'] = 'pingpong_ball' if self.finger_bodies <= fingers else None
        return obs

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
        return {}

    def _render_depth(self):
        renderer = self.renderer
        if not hasattr(renderer, 'enable_depth_rendering'):
            return np.zeros((self.height, self.width), dtype=np.uint16)
        renderer.enable_depth_rendering()
        try:
            renderer.update_scene(self.data, camera=self.cameras['wrist'])
            depth = renderer.render().copy()
        finally:
            renderer.disable_depth_rendering()
        if depth.shape != (self.height, self.width):
            raise ValueError('Unexpected wrist depth dimensions')
        return depth

    def capture_observation(self, *, cache_depth=True):
        self._observation = None
        self._tick()
        self.mj.mj_forward(self.model, self.data)
        width, height = self.width, self.height
        cid = self.model.camera(self.cameras['wrist']).id
        cam_pos = self.data.cam_xpos[cid].copy()
        cam_mat = self.data.cam_xmat[cid].reshape(3, 3).copy()
        fovy = float(self.model.cam_fovy[cid])
        obs_id, q = uuid4().hex, self.data.qpos[self.qpos].copy()
        self._observation = dict(id=obs_id, depth=self._render_depth() if cache_depth else None,
                                 cam_pos=cam_pos, cam_mat=cam_mat,
                                 fovy=fovy, width=width, height=height, q=q)
        return dict(observation_id=obs_id, width=width, height=height, fovy=fovy,
                    joint_deg=np.degrees(q).round(2).tolist())

    def plan_pick_place(self, *, mode, start_xy, target_xy=None, delta_xy_mm=None,
                        rotation_deg=0., observation_id=None, depth_zlib_b64=None):
        obs = self._observation
        if obs is None or observation_id is not None and observation_id != obs['id']:
            raise ValueError('A matching observation is required')
        if mode not in ('grab_to', 'grab_by') or not _bounded(rotation_deg, 180):
            raise ValueError('Invalid pick-and-place mode or rotation')
        cam_pos, cam_mat = obs['cam_pos'], obs['cam_mat']
        width, height = obs['width'], obs['height']
        depth = obs['depth']
        if depth_zlib_b64 is not None:
            size = width * height * 2
            try:
                if not isinstance(depth_zlib_b64, str) or len(depth_zlib_b64) > 1_000_000:
                    raise ValueError('Invalid wrist depth payload')
                decoder = zlib.decompressobj()
                raw = decoder.decompress(base64.b64decode(depth_zlib_b64, validate=True), size + 1)
                if len(raw) != size or not decoder.eof or decoder.unused_data:
                    raise ValueError('Unexpected wrist depth dimensions or stream')
                depth = np.frombuffer(raw, dtype='<u2').reshape(height, width) / 1000.
            except (binascii.Error, zlib.error) as exc:
                raise ValueError('Invalid wrist depth-zlib payload') from exc
        if depth is None:
            raise ValueError('Wrist depth-zlib input is required')
        focal = height / (2 * math.tan(math.radians(obs['fovy']) / 2))

        def surface(xy):
            nx, ny = _pair(xy, 1)
            x, y = min(round((nx + 1) * width / 2), width - 1), min(round((ny + 1) * height / 2), height - 1)
            patch = depth[max(0, y-2):y+3, max(0, x-2):x+3]
            valid = patch[(patch > 0) & (patch < 5)]
            if valid.size < 3:
                raise ValueError('Insufficient valid wrist depth')
            z = float(np.median(valid))
            return cam_pos + cam_mat @ np.array([(x+.5-width/2)*z/focal, -(y+.5-height/2)*z/focal, -z])

        pick = surface(start_xy)
        pick += .018 * _unit(pick - cam_pos)
        pick[2] = np.clip(pick[2], .020, .30)
        if mode == 'grab_to':
            place = surface(target_xy)
            place[2] = np.clip(place[2] + .055, .075, .35)
        else:
            dx, dy = _pair(delta_xy_mm, 500)
            place = pick.copy()
            place[:2] += (dx * _unit(cam_mat[:2, 0]) + dy * _unit(-cam_mat[:2, 1])) / 1000
            place[2] = max(.075, pick[2] + .055)

        if self.hand_body < 0:
            raise ValueError('No wrist hand body for planning')
        data = self.mj.MjData(self.model)
        data.qpos[:] = self.data.qpos
        data.qpos[self.qpos] = obs['q']
        self.mj.mj_forward(self.model, data)
        x = _unit(np.r_[data.xmat[self.hand_body].reshape(3, 3)[:2, 0], 0.])
        z = np.array([0., 0., -1.])
        down = np.column_stack((x, np.cross(z, x), z))
        angle = -math.radians(rotation_deg)
        c, s = math.cos(angle), math.sin(angle)
        placed = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ down
        points = {'pre_grasp': (pick + [0, 0, .12], down), 'grasp': (pick, down),
                  'lift': (np.r_[pick[:2], max(pick[2]+.14, place[2]+.08)], down),
                  'pre_place': (place + [0, 0, .10], placed), 'place': (place, placed),
                  'retreat': (place + [0, 0, .12], placed)}
        waypoints, max_err = {}, 0.
        for name, (point, rotation) in points.items():
            pos_err, rot_err = self._solve_pinch(data, point, rotation)
            if not (pos_err <= .010 and rot_err <= math.radians(5)):
                raise ValueError(f'IK failed at {name}: {pos_err*1000:.1f} mm, {math.degrees(rot_err):.1f} deg')
            waypoints[name] = data.qpos[self.qpos].tolist()
            max_err = max(max_err, pos_err)
        return dict(pick_xyz=pick.tolist(), place_xyz=place.tolist(),
                    max_ik_err_mm=round(float(max_err)*1000, 2), waypoints=waypoints)

    def _solve_pinch(self, data, point, rotation):
        mj, m, bid = self.mj, self.model, self.hand_body
        seed = data.qpos[self.qpos].copy()
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        desired, error_rot = np.empty(4), np.empty(3)
        mj.mju_mat2Quat(desired, rotation.ravel())
        for i in range(81):
            mj.mj_forward(m, data)
            current = data.xmat[bid].reshape(3, 3)
            pinch = data.xpos[bid] + current @ PINCH_LOCAL
            mj.mju_subQuat(error_rot, desired, data.xquat[bid])
            error = np.r_[point - pinch, current @ error_rot]
            pos_err, rot_err = np.linalg.norm(error[:3]), np.linalg.norm(error[3:])
            if i == 80 or pos_err < 5e-4 and rot_err < 5e-3:
                return pos_err, rot_err
            mj.mj_jac(m, data, jp, jr, pinch, bid)
            jac = np.vstack((jp, jr))[:, self.qvel]
            inverse = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), np.eye(6))
            q = data.qpos[self.qpos]
            step = inverse @ error + .05 * (np.eye(7) - inverse @ jac) @ (seed - q)
            data.qpos[self.qpos] = np.clip(q + step / max(1., np.max(abs(step)) / .25), LOWER, UPPER)

    def handle(self, op, **args):
        from .ipc import OPS
        if op not in OPS:
            raise ValueError('Unknown engine operation')
        return getattr(self, op)(**args)


def main():
    from common import logsafe
    logsafe.install(check_fd=False)

    from .ipc import serve
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--scene-path', required=True)
    parser.add_argument('--top-camera', default='top')
    parser.add_argument('--wrist-camera', default='wrist')
    parser.add_argument('--width', default=640, type=int)
    parser.add_argument('--height', default=480, type=int)
    args = parser.parse_args()
    engine = Engine(args.scene_path, top_camera=args.top_camera, wrist_camera=args.wrist_camera,
                    width=args.width, height=args.height)
    try:
        serve(args.socket, engine)
    finally:
        engine.close()


if __name__ == '__main__':
    main()
