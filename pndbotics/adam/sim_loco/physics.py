"""Adam Pro floating-base MuJoCo simulation using PNDbotics' Pro velocity config."""
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort
import yaml


LEG = ('hipPitch', 'hipRoll', 'hipYaw', 'kneePitch', 'anklePitch', 'ankleRoll')
ARM = ('shoulderPitch', 'shoulderRoll', 'shoulderYaw', 'elbow', 'wristYaw', 'wristPitch', 'wristRoll')
# LowState/LowCmd order in the vendor Pro config. MJCF actuator order differs.
MOTOR_NAMES = ([f'{joint}_{side}' for side in ('Left', 'Right') for joint in LEG]
               + ['waistRoll', 'waistPitch', 'waistYaw', 'neckYaw', 'neckPitch']
               + [f'{joint}_{side}' for side in ('Left', 'Right') for joint in ARM])


class ProSimulation:
    def __init__(self, model_repo: Path, policy_repo: Path, raw=False, baseline=False):
        scene = model_repo / 'pnd_robots/adam_pro/scene.xml'
        config_file = policy_repo / 'deploy/deploy_real/configs/adam_pro_velocity_flat.yaml'
        cfg = yaml.safe_load(config_file.read_text())
        if cfg['msg_type'] != 'adam_pro' or cfg['num_motors'] != len(MOTOR_NAMES):
            raise ValueError('Expected the PNDbotics Adam Pro velocity configuration.')
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.model.opt.timestep = 0.001
        self.raw = raw
        self.use_brake = not (raw or baseline)
        # A 15 ms target filter models a finite-bandwidth position servo in this lab.
        self.blend = 1.0 if raw else -np.expm1(-self.model.opt.timestep / 0.015)
        self.decimation = round(cfg['control_dt'] / self.model.opt.timestep)
        self.dt = self.model.opt.timestep * self.decimation
        policy_names = [MOTOR_NAMES[i] for i in cfg['joint2motor_idx']]
        self.act, self.pos, self.vel = self.addresses(policy_names)
        fixed = cfg['fixed_motor_joints']
        self.fixed_act, self.fixed_pos, self.fixed_vel = self.addresses([MOTOR_NAMES[j['motor_idx']] for j in fixed])
        self.fixed_q, self.fixed_kp, self.fixed_kd = (np.array([j[key] for j in fixed]) for key in ('q', 'kp', 'kd'))
        self.default = np.asarray(cfg['default_angles'])
        self.kp, self.kd = np.asarray(cfg['kps']), np.asarray(cfg['kds'])
        self.action_scale = np.asarray(cfg['action_scale'])
        self.pelvis = self.model.body('pelvis').id
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        policy = Path(cfg['policy_path'].replace('{PROJECT_ROOT}', str(policy_repo)))
        self.net = ort.InferenceSession(str(policy), sess_options=options, providers=['CPUExecutionProvider'])
        self.input = self.net.get_inputs()[0]
        if self.input.shape != [1, cfg['num_obs']] or self.net.get_outputs()[0].shape != [1, len(self.act)]:
            raise ValueError('Model dimensions do not match the Pro configuration.')
        self.soles = np.array([next(g for g in range(self.model.ngeom)
                                    if self.model.geom_bodyid[g] == self.model.body(name).id
                                    and self.model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
                                    and self.model.geom_contype[g])
                               for name in ('toeLeft', 'toeRight')])
        self.reset()

    def addresses(self, names):
        act = np.array([self.model.actuator(name).id for name in names])
        joint = np.array([self.model.joint(name).id for name in names])
        if not np.array_equal(self.model.actuator_trnid[act, 0], joint):
            raise ValueError('Joint and actuator names do not correspond.')
        return act, self.model.jnt_qposadr[joint], self.model.jnt_dofadr[joint]

    def reset(self):
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        d.qpos[self.pos] = self.default
        d.qpos[self.fixed_pos] = self.fixed_q
        self.goal = self.default.copy()
        self.was_moving = False
        self.brake = None
        self.reference = None
        self.measured = np.zeros(3)
        self.world_twist = np.zeros(3)
        self.action = np.zeros(len(self.act), dtype=np.float32)
        mujoco.mj_forward(m, d)
        # Place the two collision soles on the floor once at reset.
        bottoms = [d.geom_xpos[k, 2] - np.abs(d.geom_xmat[k].reshape(3, 3)[2]) @ m.geom_size[k] for k in self.soles]
        d.qpos[2] += 0.0002 - min(bottoms)
        mujoco.mj_forward(m, d)

        self.previous_com = d.subtree_com[self.pelvis, :2].copy()

    @staticmethod
    def planar_rotation(angle):
        c, s = np.cos(angle), np.sin(angle)
        return np.array([[c, -s], [s, c]])

    def policy_command(self, command):
        command = np.asarray(command, dtype=np.float64)
        body_rotation = self.data.xmat[self.pelvis].reshape(3, 3)
        yaw = np.arctan2(body_rotation[1, 0], body_rotation[0, 0])
        rotation = self.planar_rotation(yaw)
        com = self.data.subtree_com[self.pelvis, :2].copy()
        velocity = (com - self.previous_com) / self.dt
        self.previous_com = com
        twist = np.array([*velocity, self.data.sensor('imu_gyro').data[2]])
        self.world_twist += .12 * (twist - self.world_twist)
        self.measured = np.array([*(rotation.T @ self.world_twist[:2]), self.world_twist[2]])
        moving = bool(np.any(command))
        if self.raw or (not moving and self.reference is None):
            return command
        if moving and not self.was_moving:
            self.reference = np.array([*com, yaw])
        if self.was_moving and not moving:
            # A stopping gait needs room for the last step. Anchor a nearby standing target.
            capture_offset = np.clip(.15 * self.world_twist, [-.08, -.08, -.06], [.08, .08, .06])
            self.reference = np.array([*com, yaw]) + capture_offset
        self.was_moving = moving
        goal_world = self.planar_rotation(self.reference[2]) @ command[:2]
        self.reference += np.array([*goal_world, command[2]]) * self.dt
        position_error = rotation.T @ (self.reference[:2] - com)
        yaw_error = np.arctan2(np.sin(self.reference[2] - yaw), np.cos(self.reference[2] - yaw))
        if moving:
            xy = .8 * (rotation.T @ goal_world) + 2.0 * position_error + .6 * (rotation.T @ (goal_world - self.world_twist[:2]))
            turning = 1.2 * command[2] + yaw_error + .4 * (command[2] - self.measured[2])
        else:
            xy = 2.0 * position_error - .5 * self.measured[:2]
            turning = 2.0 * yaw_error - .5 * self.measured[2]
        return np.clip([*xy, turning], [-.5, -.8, -1.0], [.5, .8, 1.0])

    def step(self, command, steps=None, observe=None):
        """Advance at most one policy period, optionally sampling every physical step."""
        m, d = self.model, self.data
        steps = self.decimation if steps is None else steps
        if not 1 <= steps <= self.decimation:
            raise ValueError('steps must be within one policy period')
        moving = bool(np.any(command))
        if self.use_brake and self.was_moving and not moving:
            from braking import BrakingController
            self.brake = BrakingController(self)
            self.was_moving = False
        if moving and self.brake is not None:
            self.brake = None
            self.reference = None
            self.goal = d.qpos[self.pos].copy()
            self.action = ((self.goal - self.default) / self.action_scale).astype(np.float32)

        if self.brake is None:
            # Keep the same policy observations, gains and target filter for movement and the baseline.
            rotation = d.xmat[self.pelvis].reshape(3, 3)
            policy_input = self.policy_command(command)
            obs = np.concatenate((d.sensor('imu_gyro').data, -rotation[2], policy_input,
                                  d.qpos[self.pos] - self.default, d.qvel[self.vel], self.action))
            self.action = self.net.run(None, {self.input.name: obs.astype(np.float32)[None, :]})[0][0]
            target = self.default + self.action_scale * self.action
        else:
            position = d.subtree_com[self.pelvis, :2].copy()
            self.world_twist = np.r_[(position - self.previous_com) / self.dt, d.sensor('imu_gyro').data[2]]
            self.previous_com = position
            self.measured = np.r_[self.planar_rotation(self.pose()[3]).T @ self.world_twist[:2], self.world_twist[2]]

        for _ in range(steps):
            if self.brake is None:
                self.goal += self.blend * (target - self.goal)
                d.ctrl[self.act] = self.kp * (self.goal - d.qpos[self.pos]) - self.kd * d.qvel[self.vel]
            else:
                self.brake.apply()
            d.ctrl[self.fixed_act] = self.fixed_kp * (self.fixed_q - d.qpos[self.fixed_pos]) - self.fixed_kd * d.qvel[self.fixed_vel]
            mujoco.mj_step(m, d)
            if observe is not None:
                observe()

    def pose(self):
        w, x, y, z = self.data.qpos[3:7]
        yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        return np.r_[self.data.qpos[:3], yaw]

    def upright(self):
        _, x, y, _ = self.data.qpos[3:7]
        return bool(self.data.qpos[2] >= 0.58 and 1 - 2 * (x*x + y*y) >= 0.70)
