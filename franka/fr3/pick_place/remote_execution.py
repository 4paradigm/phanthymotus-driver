"""Use MoveIt for arm motion and retain the local Franka Hand commands."""

# =============================================================================
# 文件：franka/fr3/pick_place/remote_execution.py
# 作用：抓放的"执行器"。向上给卡片层提供 prepare()/move_remote()/open_hand()/grasp()，
#       向下调用 MoveIt（控制器 SSH）做规划、调用 native 会话做定时轨迹执行。
#       新版在这里加了：守护下降（detector 命中即 STOP）、外力测量、慢速开爪、脱手确认。
#
# 主要定义：
#   quintic_segments(times, positions, velocities, accelerations) -> (controls, bounds)
#       功能：把 MoveIt 采样点变成五次 Bernstein 控制点并给出速度/加速度/加加速度上界
#       输入：各段时间、位置、速度、加速度；输出：控制点数组与三个界
#   GraspMiss(RuntimeError)              夹空（命令成功但反馈无物体）
#   SafetyStop(RuntimeError)  [新版]     机器人进安全反射，区别于正常接触停止
#   RemoteExecution(active, arm, hand, options, state, profile, scene=None)
#       __init__                         校验 MoveIt 法兰系与实测工具系一致，初始化控制器侧影子执行器
#       idle() -> dict                   等机器人静止
#       flange_pose(ee) -> list          末端的 SDK 位姿 -> 法兰位姿
#       prepare(stage, target, *, cartesian, joint, use_ik) -> (stage, trajectory)
#                                        规划一段（joint / cartesian / IK+joint 三分支）
#       joint_candidates(stage, target_joints) -> (candidates, failure)   多次关节规划并按路径长度排序
#       approach_candidates(target) -> list                               approach 的 IK + 候选
#       prepare_trajectory(stage, target, plan, cartesian, joint)        交给控制器 worker 重定时+校验
#       build_trajectory(stage, target, plan, cartesian, joint)          （在 worker 内执行）重定时与限速
#       validate_path(stage, plan, *, sample_scale=1.)                   抽样自碰撞/桌面/手爪干涉检查
#       descent_limits() -> (planes, minimum_gap)                        下降用的桌面平面与最小间隙
#       check_descent_target(target, stage)                              检查单个下降目标点
#       move_remote(step, *, detector=None, shadow=False) -> dict        执行一段；新版支持支撑检测停爪
#       external_force(state=None) -> np.ndarray                         读 O_F_ext_hat_K 的力三分量
#       measure_empty_weight() -> np.ndarray   [新版]                    抓取前空手基线
#       measure_object_weight(*, default_n=None) -> float  [新版]        |F_带载 - F_空手| = 物体重量
#       release_baseline(samples=5) -> np.ndarray  [新版]                开爪前、同一放置位姿记一次力基线
#       confirm_release(weight_n, *, before, support_n, tolerance_n, samples) -> dict [新版]
#           功能：用"开爪前后同一位置的力差"判脱手；期望落差 = weight_n - support_n
#           输入：物体重量、开爪前基线、停爪时的支撑力；输出：drop_n/expected_n/before_n/after_n
#       open_hand(stage, speed_mm_s=None) -> float                      开爪（place_open 用慢速）
#       grasp(width)                    夹取（力/宽度双确认，夹空抛 GraspMiss）
#
# 上游调用本文件的：pick_place/__init__.py（run_transfer / observe_on_controller）、spline_worker.py。
# 本文件调用的：execution.py（基类）、hand_collision.py、kinematics.py、spline_worker.py、
#               hardware.py（local.move_timed/stop_motion/motion）、gripper_hardware.py（hand.command）。
# =============================================================================

import math
import time

import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

from .execution import OBSERVATION_TOLERANCE_DEG, PickExecution
from .hand_collision import check_table, check_descent_curve, check_path_table, frame, table_clearance, vertices
from .kinematics import Kinematics


# FR3 FCI joint limits, with a 1% margin for strict native comparisons.
JOINT_ACCELERATION_LIMIT = 10.0 * .99  # rad/s²
JOINT_JERK_LIMIT = 5000.0 * .99  # rad/s³

# 允许"起点与规划轨迹不一致时按实测姿态重规划"的阶段：都是撤离/回位动作，
# 目标位姿固定，从当前姿态重新规划是安全的；抓取链路上的动作仍然严格拒发。
RESUMABLE_STAGES = ('place_lift', 'return_to_observation')

# 放置下探的过载上限：相对"下降第一帧"的力增量超过它就 STOP 并报错。
# 这个值必须明显低于会触发 cartesian_reflex 的压迫量（实测约 20~27 N），
# 留出刹车距离，让报错来自我们自己的保护而不是 libfranka。
PLACE_PRESS_LIMIT_N = 10.


def quintic_segments(times, positions, velocities, accelerations):
    """Construct all Bernstein coefficients and derivative bounds at once."""
    dt = np.diff(times)[:, None]
    p0, p1 = positions[:-1], positions[1:]
    v0, v1 = velocities[:-1] * dt / 5, velocities[1:] * dt / 5
    a0, a1 = accelerations[:-1] * dt**2 / 20, accelerations[1:] * dt**2 / 20
    controls = np.stack((p0, p0 + v0, 2 * (p0 + v0) - p0 + a0,
                         2 * (p1 - v1) - p1 + a1, p1 - v1, p1), axis=1)
    bounds = []
    coefficients = controls
    for degree in (5, 4, 3):
        coefficients = np.diff(coefficients, axis=1) * degree / dt[:, None]
        bounds.append(float(np.max(np.abs(coefficients))))
    return controls, bounds


class GraspMiss(RuntimeError):
    """A finished grasp command with fresh feedback reporting no object."""


class SafetyStop(RuntimeError):
    """The robot entered a safety reflex; this is not a normal contact stop."""


class RemoteExecution(PickExecution):
    def __init__(self, active, arm, hand, options, state, profile, scene=None):
        super().__init__(active, arm, hand, options)
        self.profile, self.scene = profile, scene
        self.flange_to_ee = np.asarray(state['F_T_EE']).reshape(4, 4, order='F')
        self.hand_points = vertices(frame(profile, state['F_T_EE']))
        self.q = list(state['q'])
        self.goals = {}
        self.visible_surface = (np.asarray(scene['visible_surface_base_mm']) / 1000
                                if scene and scene.get('visible_surface_base_mm') else None)
        actual = np.asarray(state['O_T_EE']).reshape(4, 4, order='F')
        model_flange = np.asarray(arm.flange_at(self.q))
        sdk_flange = np.asarray(self.flange_pose(actual))
        angle = (Rotation.from_quat(model_flange[3:]).inv() * Rotation.from_quat(sdk_flange[3:])).magnitude()
        if np.linalg.norm(model_flange[:3] - sdk_flange[:3]) > .005 or angle > math.radians(2):
            raise ValueError('MoveIt flange frame does not match the measured SDK tool frame')
        from .spline_worker import initialize
        initialize(self, state)

    def idle(self):
        deadline = time.monotonic() + 3
        while True:
            state = self.fresh(self.arm, wait_for_arm=True)
            if (state.get('robot_mode') == 1 and len(state['dq']) == 7
                    and max(map(abs, state['dq'])) < .01):
                return state
            if time.monotonic() >= deadline:
                raise RuntimeError('Arm did not settle under MoveIt control')
            self.active['cancel'].wait(.025)

    def flange_pose(self, ee):
        target = np.asarray(ee) @ np.linalg.inv(self.flange_to_ee)
        return [*target[:3, 3], *Rotation.from_matrix(target[:3, :3]).as_quat()]

    def prepare(self, stage, target, *, cartesian=False, joint=False, use_ik=False):
        self.check()
        started = time.monotonic()
        self.goals[stage] = (target, dict(cartesian=cartesian, joint=joint, use_ik=use_ik))
        if use_ik:
            target_joints = self.arm.solve_ik(self.flange_pose(target), self.q)
        elif joint:
            target_joints = target
        else:
            target_joints = None

        if stage in ('approach', 'move_to_observation', 'return_to_observation') and target_joints is not None:
            candidates, failure = self.joint_candidates(stage, target_joints)
            for _, plan in sorted(candidates, key=lambda candidate: candidate[0]):
                try:
                    return self.prepare_trajectory(stage, target, plan, cartesian, joint, started)
                except ValueError as error:
                    failure = error
                except RuntimeError as error:
                    self.check()
                    failure = error
            raise failure

        if target_joints is not None:
            plan = self.arm.plan_joint(target_joints, self.q)
        elif cartesian:
            plan = self.arm.plan_cartesian([self.flange_pose(p) for p in target], .1, self.q)
        else:
            raise ValueError(f'Missing planning mode for {stage}')
        return self.prepare_trajectory(stage, target, plan, cartesian, joint, started)

    def joint_candidates(self, stage, target_joints):
        candidates = []
        failure = None
        for attempt in range(1, 4):
            self.check()
            started = time.monotonic()
            plan = None
            try:
                plan = self.arm.plan_joint(target_joints, self.q)
            finally:
                detail = plan or {}
                print(f'[fr3 joint planning] action={self.active.get("action_id")} stage={stage} '
                      f'attempt={attempt} rpc_s={time.monotonic()-started:.3f} '
                      f'moveit_s={detail.get("planning_s")} code={detail.get("code")}', flush=True)
            if plan.get('code') != 1 or not plan.get('succeeded') or not plan.get('points'):
                failure = RuntimeError(f'MoveIt failed to plan {stage} (code={plan.get("code")})')
                continue
            positions = np.asarray([point['positions'] for point in plan['points']], dtype=float)
            if positions.ndim != 2 or positions.shape[1] != 7 or not np.isfinite(positions).all():
                failure = ValueError(f'Invalid MoveIt joint positions during {stage}')
                continue
            candidates.append((float(np.abs(np.diff(positions, axis=0)).sum()), plan))
        return candidates, failure

    def approach_candidates(self, target):
        started = time.monotonic()
        try:
            joints = self.arm.solve_ik(self.flange_pose(target), self.q)
        finally:
            print(f'[fr3 approach IK] action={self.active.get("action_id")} '
                  f'rpc_s={time.monotonic()-started:.3f}', flush=True)
        candidates, failure = self.joint_candidates('approach', joints)
        if not candidates:
            raise failure
        return candidates

    def prepare_trajectory(self, stage, target, plan, cartesian, joint, started=None):
        from .spline_worker import checked_spline
        self.check()
        requested = time.monotonic()
        trajectory, end = checked_spline(self, stage, target, plan, cartesian, joint)
        self.check()
        if trajectory is not None:
            self.q = end
        rpc = f'planning_rpc_s={requested-started:.3f} ' if started is not None else ''
        print(f'[fr3 spline] action={self.active.get("action_id")} stage={stage} '
              f'{rpc}controller_s={time.monotonic()-requested:.3f}', flush=True)
        return stage, trajectory

    def build_trajectory(self, stage, target, plan, cartesian, joint):
        if (plan.get('code') != 1 or not plan.get('points')
                or (cartesian and plan.get('fraction') != 1.)
                or (not cartesian and not plan.get('succeeded'))):
            raise RuntimeError(f'MoveIt failed to plan {stage} (code={plan.get("code")}, fraction={plan.get("fraction")})')
        planned = time.monotonic()
        names = plan['joint_names']
        order = [names.index(f'fr3_joint{i}') for i in range(1, 8)]
        samples = plan['points']
        positions = np.asarray([sample['positions'] for sample in samples])[:, order]
        if np.max(np.abs(positions[0] - self.q)) > .003:
            raise RuntimeError(f'MoveIt {stage} trajectory starts at a different pose')
        if len(samples) == 1:
            if not joint or np.max(np.abs(positions[0] - target)) > .003:
                raise RuntimeError(f'MoveIt returned no motion for {stage}')
            return stage, None
        speed = math.radians(self.options.get(
            'place_speed_deg_s', self.options['speed_deg_s'])
            if stage == 'place_descend' else self.options['speed_deg_s'])
        times = np.array([sample['time_ns'] for sample in samples], dtype=float) / 1e9
        if times[0] != 0 or not np.all(np.diff(times) > 0):
            raise RuntimeError('MoveIt returned invalid trajectory timing')
        # 放置段故意不再注入桌面余量平面：它靠接触检测终止，reflex 做最后兜底。
        if stage in ('descend', 'miss_retreat'):
            descent_planes, minimum_gap = self.descent_limits()
        # Make every segment quintic, with a stationary start and end, so
        # controller interpolation is continuous through acceleration.
        derivatives = []
        for key in ('velocities', 'accelerations'):
            values = [sample[key] or [0.] * 7 for sample in samples]
            if any(len(value) != 7 for value in values):
                raise ValueError(f'Invalid MoveIt {key} during {stage}')
            values = np.asarray(values, dtype=float)
            if not np.isfinite(values).all():
                raise ValueError(f'Invalid MoveIt {key} during {stage}')
            values[[0, -1]] = 0.
            derivatives.append(values)
        velocities, accelerations = derivatives
        self.check()
        controls, (velocity, acceleration, jerk) = quintic_segments(
            times, positions, velocities[:, order], accelerations[:, order])
        limits = {'sample_period': .001001 / float(np.min(np.diff(times))),
                  'speed': velocity / speed * 1.01,
                  'acceleration': math.sqrt(acceleration / JOINT_ACCELERATION_LIMIT),
                  'jerk': (jerk / JOINT_JERK_LIMIT) ** (1./3.)}
        limiting = max(limits, key=limits.get)
        factor = limits[limiting]
        if times[-1] * factor > 359.:
            raise ValueError(f'Continuous position trajectory for {stage} exceeds execution time limit')
        for sample, v, a in zip(samples, (velocities / factor).tolist(),
                                (accelerations / factor**2).tolist()):
            sample['time_ns'] = round(sample['time_ns'] * factor)
            sample['velocities'] = v
            sample['accelerations'] = a
        if stage in ('descend', 'miss_retreat'):
            plan['descent_planes'] = descent_planes
            plan['descent_min_gap_m'] = minimum_gap
        plan['segments'] = list(zip((times[1:] * factor).tolist(), controls.tolist()))
        retimed = time.monotonic()
        self.validate_path(stage, plan, sample_scale=factor)
        print(f"[fr3 timing] action={self.active.get('action_id')} stage={stage} "
              f"checks_s={time.monotonic()-planned:.3f} "
              f"retime_s={retimed-planned:.3f} validation_s={time.monotonic()-retimed:.3f} "
              f"speed_deg_s={math.degrees(speed):.2f} nominal_s={times[-1]:.3f} "
              f"retimed_s={times[-1]*factor:.3f} limiting={limiting} factor={factor:.2f}", flush=True)
        self.q = positions[-1].tolist()
        return stage, plan

    def validate_path(self, stage, plan, *, sample_scale=1.):
        plane = self.scene or self.profile.get('table_plane')
        if plane:
            table = np.asarray(plane.get('table_point_base_mm', plane.get('point_base_mm'))) / 1000
            normal = np.asarray(plane.get('table_normal_base', plane.get('normal_base')))
            if (table.shape != (3,) or normal.shape != (3,) or not np.isfinite(table).all()
                    or not np.isclose(np.linalg.norm(normal), 1., atol=.001)):
                raise ValueError('Invalid table plane')
        elif self.profile.get('tool_frame'):
            raise ValueError('Calibrated table plane is required for remote motion')
        minimum = math.inf
        start = 0.
        for stop, controls in plan['segments']:
            self.check()
            curve = BPoly(np.asarray(controls)[:, None, :], [start, stop])
            if 'descent_planes' in plan:
                minimum = min(minimum, check_descent_curve(
                    self.model, curve, self.hand_points, plan['descent_planes'], self.check,
                    minimum_gap=plan['descent_min_gap_m']))
            interval = np.linspace(start, stop, max(8, int(np.ceil((stop - start) / (.01 * sample_scale))) + 1))
            samples = curve(interval)
            for first in range(0, len(samples), 64):
                self.check()
                batch = samples[first:first+64]
                chains, starts, ends = self.model.geometry(batch)
                clearances = self.model.sample_clearances(starts, ends)
                for q, chain, a, b, clearance in zip(batch, chains, starts, ends, clearances):
                    self.check()
                    self.model.cache_sample(q, chain, a, b)
                    if np.any(q < self.model.low) or np.any(q > self.model.high):
                        j = np.flatnonzero((q < self.model.low) | (q > self.model.high))[0]
                        lo, hi, actual = map(math.degrees, (self.model.low[j], self.model.high[j], q[j]))
                        raise ValueError(f'Joint {j+1} at {actual:.3f} deg outside [{lo:.3f}, {hi:.3f}] during {stage}')
                    if clearance <= .02:
                        raise ValueError(f'Arm self-collision clearance violated during {stage}')
                    if plane and stage not in ('place_descend', 'place_lift'):
                        check_path_table(self.model, q, self.hand_points, table, normal, stage, self.profile)
                    if self.visible_surface is not None and stage in ('approach', 'descend'):
                        ee = self.model.pose(q)
                        local = (self.visible_surface - ee[:3, 3]) @ ee[:3, :3]
                        if np.any(np.all((local >= [-.03164, -.10399, -.12944])
                                         & (local <= [.03164, .10043, -.03744]), axis=1)):
                            raise ValueError(f'Hand housing intersects the target during {stage}')
            start = stop
        if 'descent_planes' in plan:
            plan['descent_gap_bound_mm'] = minimum * 1000

    def descent_limits(self):
        plane = self.scene or self.profile.get('table_plane')
        if not plane:
            raise ValueError('A table plane is required to verify descent clearance')
        table = np.asarray(plane.get('table_point_base_mm', plane.get('point_base_mm'))) / 1000
        normal = np.asarray(plane.get('table_normal_base', plane.get('normal_base')))
        if (table.shape != (3,) or normal.shape != (3,) or not np.isfinite(table).all()
                or not np.isclose(np.linalg.norm(normal), 1., atol=.001)):
            raise ValueError('Invalid table plane')
        allowance = self.profile.get('descent_clearance_allowance_mm', 0)
        if type(allowance) not in (int, float) or not math.isfinite(allowance) or allowance < 0:
            raise ValueError('Invalid descent clearance allowance')
        # Apply the measured allowance to collision checking only.
        descent_planes = [(table + normal * (allowance / 1000), normal)]
        clearance_mm = self.profile.get('descent_min_clearance_mm', 5)
        if type(clearance_mm) not in (int, float) or not math.isfinite(clearance_mm) or clearance_mm < 1:
            raise ValueError('Invalid descent minimum clearance')
        minimum_gap = clearance_mm / 1000
        fixed = self.profile.get('table_plane')
        if fixed and fixed is not plane:
            fixed_table = np.asarray(fixed['point_base_mm']) / 1000
            fixed_normal = np.asarray(fixed['normal_base'])
            if (fixed_table.shape != (3,) or fixed_normal.shape != (3,)
                    or not np.isfinite(fixed_table).all()
                    or not np.isclose(np.linalg.norm(fixed_normal), 1., atol=.001)):
                raise ValueError('Invalid calibrated table plane')
            descent_planes.append((fixed_table, fixed_normal))
        return descent_planes, minimum_gap

    def check_descent_target(self, target, stage):
        planes, minimum_gap = self.descent_limits()
        for table, normal in planes:
            check_table(target, self.hand_points, table, normal, stage, minimum_gap=minimum_gap)

    def move_remote(self, step, *, detector=None, shadow=False):
        """Execute one planned step; optionally stop on table support.

        ``detector`` is only used for ``place_descend``.  A support stop is a
        controlled ``STOP`` that ends as ``cancelled`` in the native protocol;
        that status is converted to ``contact=True`` for this stage only.
        """
        self.check()
        stage, trajectory = step
        self.active['stage'] = stage
        self.active['contact_stop'] = False
        self.active.pop('shadow_logged', None)
        if trajectory:
            names = trajectory['joint_names']
            order = [names.index(f'fr3_joint{i}') for i in range(1, 8)]
            start = np.asarray(trajectory['points'][0]['positions'])[order]
            measured = np.asarray(self.idle()['q'])
            deviation = np.max(np.abs(measured - start))
            tolerance = math.radians(OBSERVATION_TOLERANCE_DEG)
            # 抬起/回位这类"从当前位置撤离"的动作，起点偏差不是异常而是预期：
            # place_descend 在支撑点会提前停，实际落点与规划期算出的 lift 起点
            # 相差可达十几度。这类阶段允许按实测姿态重规划，其余阶段仍直接拒发。
            if deviation > tolerance and stage not in RESUMABLE_STAGES:
                raise RuntimeError(f'Arm moved more than {OBSERVATION_TOLERANCE_DEG:g} degree before '
                                   f'{stage}; trajectory withheld')
            if deviation > .0005:
                if self.active.get('grasp_retreat_mm') and stage in ('approach', 'descend'):
                    raise RuntimeError(f'Arm moved from the verified start of {stage}; shallower pick withheld')
                goal, options = self.goals[stage]
                self.q = measured.tolist()
                if deviation > tolerance:
                    print(f'[fr3 replan] action={self.active.get("action_id")} stage={stage} '
                          f'start_offset_deg={math.degrees(deviation):.3f} replanned from measured joints',
                          flush=True)
                _, trajectory = self.prepare(stage, goal, **options)
                if trajectory is None:
                    self.active['last_completed_stage'] = stage
                    return dict(contact=False, stage=stage)
                names = trajectory['joint_names']
                order = [names.index(f'fr3_joint{i}') for i in range(1, 8)]
                start = np.asarray(trajectory['points'][0]['positions'])[order]
                if np.max(np.abs(np.asarray(self.idle()['q']) - start)) > .001:
                    raise RuntimeError(f'Arm moved after replanning {stage}; trajectory withheld')
            local = self.arm.local
            duration = trajectory['segments'][-1][0]
            tolerance = math.radians(.1)
            if stage in ('approach', 'descend', 'miss_retreat'):
                hand = self.fresh(self.hand)
                if hand['is_grasped'] or abs(hand['width'] - self.opening) > .001:
                    raise RuntimeError('Hand left its open position before grasp')

            def check_live_descent(state):
                actual = np.asarray(state['O_T_EE']).reshape(4, 4, order='F')
                gap = min(table_clearance(actual, self.hand_points, table, normal)
                          for table, normal in trajectory['descent_planes'])
                minimum_gap = trajectory['descent_min_gap_m']
                if not math.isfinite(gap) or gap < minimum_gap:
                    raise RuntimeError(f'Measured hand clearance {gap*1000:.2f} mm below {minimum_gap*1000:g} mm during {stage}')

            if stage in ('descend', 'miss_retreat'):
                check_live_descent(self.fresh(self.arm))
            if stage == 'place_descend' and detector is not None:
                end = np.asarray(trajectory['points'][-1]['positions'])[order]
                detector.set_direction(start.tolist(), end.tolist())
                # 每段 5 mm 重取参考点。判据是"本段内的力跳变"（|Δ| ≥ αW），参考点必须是
                # 本段起点，否则整段 180 mm 的姿态偏置漂移（实测 −7 → −27 N）会盖掉跳变；
                # 不再累计"已转移负载"，因为转移量本身被偏置污染、测不准。
                detector.tare(self.fresh(self.arm))
            speed_deg = (self.options.get('place_speed_deg_s', self.options['speed_deg_s'])
                         if stage == 'place_descend' else self.options['speed_deg_s'])
            command = local.move_timed(self.active['owner'], trajectory['segments'],
                                       math.radians(speed_deg), tolerance, duration + 8)

            def feedback(state):
                if stage in ('descend', 'miss_retreat'):
                    check_live_descent(state)
                if detector is None or stage != 'place_descend':
                    return
                if state.get('robot_mode') == 4:
                    raise SafetyStop('Franka reflex during place descent; recover manually')
                hit, signal, ratio = detector.update(state)
                # 支撑探针：每 0.2 s 打一行。力通道看 support_n，跟随误差通道看 error_deg；
                # target 在跟随误差模式下是角度门槛，所以先做 None 安全处理。
                now = time.monotonic()
                if now - self.active.get('support_probe_t', 0.) >= .2:
                    self.active['support_probe_t'] = now
                    target = detector.target_n
                    target_text = (f'{target:.3f}' if target is not None
                                   else f'{detector.threshold_deg:.3f}deg')
                    print(f'[fr3 support probe] action={self.active.get("action_id")} '
                          f'stage={stage} mode={detector.mode} signal={signal:.4f} '
                          f'mon_n={detector.monitor_n:.3f} '
                          f'error_deg={math.degrees(detector.last_error_rad):.4f} ratio={ratio:.3f} '
                          f'target={target_text} hits={detector.hit}', flush=True)
                # 过载保护：不管判定走哪个通道，力只要相对"下降第一帧"再涨 PLACE_PRESS_LIMIT_N
                # 就自己 STOP 并报错。柔顺控制下关节滞后到不了反射阈值，但外力估计会一路涨到
                # 20 N 以上才由 libfranka 判 cartesian_reflex——那是它替我们刹车，太晚了。
                base = self.active.setdefault('descend_monitor0', detector.monitor_n)
                press = abs(detector.monitor_n - base)
                if press > PLACE_PRESS_LIMIT_N:
                    print(f'[fr3 place overload] action={self.active.get("action_id")} '
                          f'stage={stage} mode={detector.mode} press_n={press:.3f} '
                          f'limit_n={PLACE_PRESS_LIMIT_N:g} mon_n={detector.monitor_n:.3f}', flush=True)
                    try:
                        self.arm.stop_motion(owner=self.active['owner'],
                                             command_id=self.active.get('command_id'))
                    except Exception as exc:
                        print(f'[fr3 place overload stop failed] {exc}', flush=True)
                    raise RuntimeError(
                        f'Place descent pressed {press:.3f} N past the first sample without a contact '
                        f'verdict; stopped before the robot reflex')
                if not hit:
                    return
                detail = (f'action={self.active.get("action_id")} stage={stage} '
                          f'mode={detector.mode} support_n={signal:.3f} ratio={ratio:.3f} '
                          f'weight_n={detector.weight_n:.3f} shadow={shadow}')
                if shadow:
                    if not self.active.get('shadow_logged'):
                        self.active['shadow_logged'] = True
                        print('[fr3 support shadow] ' + detail, flush=True)
                    return
                if not self.active.get('contact_stop'):
                    self.active['contact_stop'] = True
                    print('[fr3 support stop] ' + detail, flush=True)
                    try:
                        self.arm.stop_motion(owner=self.active['owner'],
                                             command_id=self.active.get('command_id'))
                    except Exception as exc:
                        # The motion may have completed between the sample and
                        # STOP.  Keep contact_stop set and let the post-wait
                        # check below classify the finished motion as contact.
                        print(f'[fr3 support stop failed] {exc}', flush=True)

            try:
                self.wait(self.arm, command, duration + 10, 'command_id',
                          arm_feedback=feedback if stage in ('descend', 'miss_retreat', 'place_descend') else None)
            except RuntimeError:
                if (stage == 'place_descend' and self.active.get('contact_stop')
                        and self.arm.motion(command).get('status') in ('cancelled', 'succeeded')):
                    self.active['last_completed_stage'] = stage
                    print(f'[fr3 support confirmed] action={self.active.get("action_id")} '
                          f'support_n={detector.last_support_n:.3f} '
                          f'ratio={detector.last_ratio:.3f}', flush=True)
                    return dict(contact=True, stage=stage,
                                support_n=detector.last_support_n if detector else None,
                                support_ratio=detector.last_ratio if detector else None,
                                detector_mode=detector.mode if detector else None,
                                weight_n=detector.weight_n if detector else None,
                                shadow=shadow)
                raise
            if stage == 'place_descend' and self.active.get('contact_stop'):
                self.active['last_completed_stage'] = stage
                print(f'[fr3 support confirmed] action={self.active.get("action_id")} '
                      f'support_n={detector.last_support_n:.3f} '
                      f'ratio={detector.last_ratio:.3f}', flush=True)
                return dict(contact=True, stage=stage,
                            support_n=detector.last_support_n if detector else None,
                            support_ratio=detector.last_ratio if detector else None,
                            detector_mode=detector.mode if detector else None,
                            weight_n=detector.weight_n if detector else None,
                            shadow=shadow)
            target = np.asarray(trajectory['points'][-1]['positions'])[order]
            deadline = time.monotonic() + 5
            while True:
                sample = self.fresh(self.arm)
                measured = np.asarray(sample['q'])
                errors = np.abs(measured - target)
                worst = int(np.argmax(errors))
                speed = max(map(abs, sample['dq']))
                if errors[worst] <= tolerance and speed < .01:
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError(
                        f'Arm did not settle after {stage}: J{worst+1} '
                        f'target={math.degrees(target[worst]):.3f} deg, '
                        f'actual={math.degrees(measured[worst]):.3f} deg, '
                        f'error={math.degrees(errors[worst]):.3f} deg (limit={math.degrees(tolerance):.3f} deg), '
                        f'max speed={math.degrees(speed):.3f} deg/s (limit=0.573 deg/s)'
                    )
                self.active['cancel'].wait(.05)
            if stage in ('descend', 'miss_retreat'):
                check_live_descent(sample)
            self.arm_commands += 1
            result = dict(contact=False, stage=stage,
                          support_n=detector.last_support_n if detector else None,
                          support_ratio=detector.last_ratio if detector else None,
                          detector_mode=detector.mode if detector else None,
                          weight_n=detector.weight_n if detector else None,
                          shadow=shadow,
                          shadow_hit=bool(detector and detector.hit) if shadow else False)
            self.active['last_completed_stage'] = stage
            return result
        self.active['last_completed_stage'] = stage
        return dict(contact=False, stage=stage)

    def external_force(self, state=None):
        state = self.fresh(self.arm) if state is None else state
        wrench = state.get('O_F_ext_hat_K')
        if wrench is None:
            raise RuntimeError('O_F_ext_hat_K is unavailable; rebuild native with external_wrench')
        values = np.asarray(wrench, dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise RuntimeError('Invalid O_F_ext_hat_K from the native reader')
        return values[:3].copy()

    def _force_average(self, samples=5):
        values = []
        for _ in range(samples):
            self.check()
            values.append(self.external_force())
            self.active['cancel'].wait(.02)
        return np.mean(np.vstack(values), axis=0)

    def measure_empty_weight(self):
        self.empty_force = self._force_average()
        print(f'[fr3 weight] action={self.active.get("action_id")} '
              f'empty_force_n={np.round(self.empty_force, 3).tolist()}', flush=True)
        return self.empty_force

    def measure_object_weight(self, *, default_n=None):
        if getattr(self, 'empty_force', None) is None:
            raise RuntimeError('Empty-hand force was not measured before grasp')
        loaded = self._force_average()
        weight = float(np.linalg.norm(loaded - self.empty_force))
        # A genuinely light object stays below contact_min_n and uses the
        # following-error path.  Only a near-zero (sensor-failure) estimate is
        # replaced by the configured fallback.
        if not math.isfinite(weight) or weight < .02:
            if default_n is None:
                raise RuntimeError('Object weight estimate is too small; configure place_weight_default_n')
            weight = float(default_n)
        self.object_weight_n = weight
        print(f'[fr3 weight] action={self.active.get("action_id")} '
              f'loaded_force_n={np.round(loaded, 3).tolist()} weight_n={weight:.3f}', flush=True)
        return weight

    def release_baseline(self, samples=5):
        """Sample the wrench at the release pose while the object is still held."""
        before = self._force_average(samples)
        self.release_before = before
        print(f'[fr3 release] action={self.active.get("action_id")} '
              f'before_open_n={np.round(before, 3).tolist()}', flush=True)
        return before

    def confirm_release(self, weight_n, *, before=None, support_n=None,
                        tolerance_n=None, samples=5):
        """Confirm the object left the hand from the same-pose drop in force.

        ``before`` is sampled at the release pose with the object still gripped,
        so the pose-dependent model bias of O_F_ext_hat_K cancels out.  At the
        stop the hand carried only ``weight_n - support_n``; that, not the full
        weight, is the drop this check can see.  When the guarded stop already
        transferred most of the weight the signal is smaller than the noise, so
        the check stays a warning and the hand feedback decides.
        """
        if before is None:
            before = getattr(self, 'release_before', None)
        if before is None:
            raise RuntimeError('Release baseline was not sampled before opening')
        before = np.asarray(before, dtype=float)
        if before.shape != (3,) or not np.isfinite(before).all():
            raise RuntimeError('Invalid release baseline wrench')
        carried = max(0., float(weight_n) - max(0., float(support_n or 0.)))
        meaningful = carried > 1.
        limit = tolerance_n if tolerance_n is not None else max(.8, .5 * carried)
        deadline = time.monotonic() + 1.
        drop = 0.
        while True:
            self.check()
            after = self._force_average(samples)
            drop = float(np.linalg.norm(after - before))
            # 只设下界：开爪时会同时卸掉"物体残余重量 + 手指夹持反力"，实测 drop 会明显
            # 大于 carried（3.98 N vs 1.33 N），所以"掉得比预期多"不是异常，不做上界。
            hit = drop >= carried * .5 if meaningful else drop <= limit
            print(f'[fr3 release] action={self.active.get("action_id")} drop_n={drop:.3f} '
                  f'carried_n={carried:.3f} limit_n={limit:.3f} meaningful={meaningful} '
                  f'before_n={np.round(before, 3).tolist()} after_n={np.round(after, 3).tolist()}',
                  flush=True)
            if hit:
                return dict(ok=True, drop_n=drop, expected_n=carried,
                            overshoot_n=max(0., drop - carried),
                            before_n=before.tolist(), after_n=after.tolist())
            if time.monotonic() >= deadline:
                if meaningful:
                    raise RuntimeError(
                        f'Release was not confirmed: same-pose force drop {drop:.3f} N while the '
                        f'hand carried {carried:.3f} N before opening '
                        f'(before={np.round(before, 3).tolist()}, after={np.round(after, 3).tolist()})')
                print(f'[fr3 release weak] action={self.active.get("action_id")} drop_n={drop:.3f} '
                      f'below limit_n={limit:.3f}; the stop left only {carried:.3f} N in the hand, '
                      f'so release rests on hand feedback', flush=True)
                return dict(ok=True, weak=True, drop_n=drop, expected_n=carried,
                            before_n=before.tolist(), after_n=after.tolist())
            self.active['cancel'].wait(.05)

    def open_hand(self, stage, speed_mm_s=None):
        self.active['stage'] = stage
        hand = self.fresh(self.hand)
        opening = self.opening = min(hand['max_width'], .08)
        if opening <= 0:
            raise RuntimeError('Invalid calibrated hand opening')
        if abs(hand['width'] - opening) <= .001 and not hand['is_grasped']:
            return opening

        if speed_mm_s is None:
            speed_mm_s = (self.options.get('place_open_speed_mm_s', self.options['speed_mm_s'])
                          if stage == 'place_open' else self.options['speed_mm_s'])
        if (isinstance(speed_mm_s, bool) or not isinstance(speed_mm_s, (int, float))
                or not math.isfinite(speed_mm_s) or not .1 <= speed_mm_s <= 100.):
            raise ValueError('Hand opening speed must be in [0.1, 100] mm/s')
        requested_at = time.monotonic_ns()
        command = self.hand.command(self.active['owner'], 'set_position', width_m=opening,
                                    speed_m_s=speed_mm_s/1000, timeout_s=15)
        self.wait(self.hand, command, 17, 'hand_command_id')
        # The native success event can arrive before the matching width sample.
        deadline = time.monotonic() + .5
        while True:
            self.check()
            hand = self.hand.snapshot()
            if (hand.get('sdk_received_ns', 0) > requested_at
                    and hand.get('connected') and hand.get('control_ready')
                    and 0 <= hand['data_age_ms'] <= 220
                    and abs(hand['width'] - opening) <= .001 and not hand['is_grasped']):
                return opening
            if time.monotonic() >= deadline:
                width = hand.get('width')
                actual = f'{width*1000:.2f} mm' if width is not None else 'unavailable'
                raise RuntimeError(f'Hand opening was not confirmed (target={opening*1000:.2f} mm, '
                                   f'feedback={actual}, is_grasped={hand.get("is_grasped")})')
            self.active['cancel'].wait(.02)

    def grasp(self, width):
        self.active.update(stage='pick_close', holding_object_possible=True)
        failure = None
        for attempt in range(2):
            requested_at = time.monotonic_ns()
            command = self.hand.command(self.active['owner'], 'grasp', width_m=width,
                                        speed_m_s=self.options['speed_mm_s']/1000, force_n=self.options['force_n'],
                                        epsilon_inner_m=.010, epsilon_outer_m=.010, timeout_s=15)
            try:
                self.wait(self.hand, command, 17, 'hand_command_id')
                break
            except RuntimeError as error:
                if (self.hand.motion(command).get('status') != 'failed'
                        or str(error) != 'Gripper command returned false'):
                    raise
                measured = self.fresh(self.hand)
                if (attempt or not .005 < measured['width'] < min(measured['max_width'], .08)-.002):
                    failure = error
                    break
                width = measured['width']

        deadline = time.monotonic() + 2
        while True:
            measured = self.fresh(self.hand)
            sdk_ns = measured.get('sdk_received_ns', 0)
            if requested_at < sdk_ns and time.monotonic_ns() - sdk_ns <= 220_000_000:
                if measured['is_grasped']:
                    if failure:
                        raise failure
                    return
                if time.monotonic() >= deadline:
                    raise GraspMiss('Grasp was not confirmed')
            if time.monotonic() >= deadline:
                raise RuntimeError('Fresh grasp feedback was not confirmed; lift withheld')
            self.active['cancel'].wait(.02)
