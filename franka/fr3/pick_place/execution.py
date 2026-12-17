"""Shared feedback and cancellation for FR3 motion."""

# =============================================================================
# 文件：franka/fr3/pick_place/execution.py
# 作用：抓放共用的"参数表 + 反馈/超时/取消"基类。所有运动段都通过这里的 check()/fresh()/wait()
#       来判断"能不能继续、命令是否结束"。新版在这里新增了放置参数表与校验函数。
#
# 主要定义：
#   SPEED_CONFIG                   速度参数表 (低, 高, 默认, 标题)
#   PLACE_CONFIG   [新版]          放置参数表：place_pre_mm / place_search_mm / place_speed_deg_s /
#                                  place_support_alpha / place_contact_min_n / place_weight_default_n /
#                                  place_open_speed_mm_s / place_debounce /
#                                  place_following_error_deg / place_force_sign
#   place_parameters(config) -> dict [新版]
#       功能：逐个范围校验 PLACE_CONFIG，并校验 place_shadow(bool) 与 on_no_contact('error'|'open')
#       输入：config（卡片当前配置字典）；输出：可直接并入 options 的 dict
#   parameters(config) -> dict              速度/夹持力参数校验
#   PickExecution(active, arm, hand, options)
#       check()                         超时/取消检查（规划 deadline、总 deadline、cancel 事件）
#       fresh(session, *, wait_for_arm=False) -> dict   取"新鲜"反馈（手爪 220 ms / 臂 300 ms）
#       wait(session, command, timeout, key, *, arm_feedback=None) -> dict
#                                       轮询运动终态；顺带做掉件检查、开爪检查、逐帧回调
#       stop_pending()                  停止仍在进行的运动并确认
#
# 上游调用本文件的：pick_place/__init__.py、remote_execution.py（继承 PickExecution）。
# 本文件调用的：无（只用 time / math / active 字典）。
# =============================================================================

import math
import time

OBSERVATION_TOLERANCE_DEG = 1.0

# 放置下探的分段步长：一次规划到底会因 IK / 碰撞检查失败，改为每步 5mm，
# 段间重新规划，任何一段检测到支撑就立刻停。改这里就能调细/调粗。
# 注意：步长不要回到 20mm 量级。段目标越深，接触时实际位置落后指令越多，
# libfranka 的 cartesian_reflex（跟踪误差）会先于支撑力检测 abort 动作。
PLACE_SEARCH_STEP_MM = 5.

# 放置完成后沿桌面法向抬起的距离。必须按"实测姿态 + 固定抬升量"在运行时现算：
# 搜索下探会在支撑点提前停，实际落点深于预放置位姿，规划期生成的 place_lift
# 起点与实测关节角差好几度，会被起点守卫整条拒发。
PLACE_LIFT_MM = 150.

SPEED_CONFIG = {
    # Same ceiling as joint_control; the native side also enforces libfranka's
    # per-joint velocity limits on every timed segment.
    'speed_deg_s': (.1, 10, 5, 'Arm joint speed limit (deg/s)'),
    'speed_mm_s': (.1, 100, 20, 'Gripper opening and closing speed (mm/s)'),
}

# Guarded placement.  Numeric entries are (low, high, default, title); the two
# non-numeric switches are validated in place_parameters().
PLACE_CONFIG = {
    'place_pre_mm': (5., 80., 30., 'Pre-place height above planned land (mm)'),
    'place_search_mm': (0., 200., 8., 'Maximum guarded search below land (mm)'),
    'place_speed_deg_s': (.1, 5., 2., 'Guarded descent joint speed (deg/s)'),
    'place_support_alpha': (.5, 1., .9, 'Required table support fraction'),
    'place_contact_min_n': (.2, 10., 2., 'Minimum support force (N)'),
    'place_weight_default_n': (.2, 50., 5., 'Fallback object weight (N)'),
    'place_open_speed_mm_s': (.5, 20., 8., 'Release opening speed (mm/s)'),
    'place_debounce': (1, 20, 4, 'Consecutive detector samples'),
    'place_following_error_deg': (.02, 2., .2, 'Light-object following-error threshold (deg)'),
    'place_force_sign': (-1., 1., 1., 'Sign of external force along table normal'),
}


def place_parameters(config):
    values = {}
    for name, (low, high, default, _) in PLACE_CONFIG.items():
        value = config.get(name, default)
        if (type(value) not in (int, float) or not math.isfinite(value)
                or not low <= value <= high):
            raise ValueError(f'{name} must be configured in [{low}, {high}]')
        if name == 'place_force_sign' and value not in (-1, 1):
            raise ValueError('place_force_sign must be +1 or -1')
        if name == 'place_debounce' and type(value) is not int:
            raise ValueError('place_debounce must be an integer')
        values[name] = value
    shadow = config.get('place_shadow', True)
    if type(shadow) is not bool:
        raise ValueError('place_shadow must be a boolean')
    no_contact = config.get('on_no_contact', 'error')
    if no_contact not in ('error', 'open'):
        raise ValueError('on_no_contact must be error or open')
    values.update(place_shadow=shadow, on_no_contact=no_contact)
    return values


def parameters(config):
    values = {}
    limits = [(name, low, high, default)
              for name, (low, high, default, _) in SPEED_CONFIG.items()]
    for name, low, high, default in [*limits, ('force_n', 30, 70, None)]:
        value = config.get(name, default)
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'{name} must be finite and at least {low}' if math.isinf(high)
                             else f'{name} must be configured in [{low}, {high}]')
        values[name] = value
    return values


class PickExecution:
    def __init__(self, active, arm, hand, options):
        self.active, self.arm, self.hand, self.options = active, arm, hand, options
        self.deadline = time.monotonic()+1100
        self.planning_deadline = None
        self.arm_commands = 0
        self.peak_speed = 0.0

    def check(self):
        now = time.monotonic()
        if self.planning_deadline is not None and now >= self.planning_deadline:
            raise TimeoutError('MoveIt candidate planning deadline')
        if now >= self.deadline:
            raise TimeoutError('Pick execution exceeded its deadline')
        if self.active['cancel'].is_set():
            raise RuntimeError('Pick cancelled')

    def fresh(self, session, *, wait_for_arm=False):
        self.check()
        is_gripper = session is self.hand
        max_age_ms = 220 if is_gripper else 300
        deadline = time.monotonic() + 2 if wait_for_arm and not is_gripper else None
        waited = False
        while True:
            value = session.snapshot()
            age = value.get('data_age_ms')
            ready = value.get('connected') and value.get('control_ready')
            valid_age = type(age) in (int, float) and age >= 0
            if ready and valid_age and age <= max_age_ms:
                if waited:
                    self.active['feedback_recoveries'] = self.active.get('feedback_recoveries', 0) + 1
                return value
            if ready and valid_age and deadline is not None and time.monotonic() < deadline:
                # Only wait before a new motion. Keep the in-motion watchdog immediate.
                waited = True
                self.active['cancel'].wait(.025)
                self.check()
                continue
            device = 'Gripper' if is_gripper else 'Arm'
            detail = value.get('control_error') or value.get('error') or 'fresh control feedback required'
            if not is_gripper:
                timing = {key: value.get(key) for key in
                          ('capture_gap_ms', 'capture_to_publish_ms', 'publish_to_python_ms')}
                print(f'[fr3 feedback timeout] action={self.active.get("action_id")} '
                      f'stage={self.active.get("stage")} age_ms={age} timing={timing}', flush=True)
            raise RuntimeError(f"{device}: {detail} (connected={value.get('connected')}, "
                               f"ready={value.get('control_ready')}, age_ms={age})")

    def wait(self, session, command, timeout, key, *, arm_feedback=None):
        self.active[key] = command
        deadline = time.monotonic()+timeout
        while True:
            self.check()
            result = session.motion(command)
            if result['status'] in ('succeeded', 'failed', 'cancelled', 'rejected'):
                if key == 'hand_command_id' or result['status'] in ('succeeded', 'rejected'):
                    self.active[key] = None
                if result['status'] != 'succeeded':
                    raise RuntimeError(result.get('error') or result['status'])
                return result
            if key == 'command_id' and self.active.get('stage') in ('lift', 'move_to_place', 'place_descend') and not self.fresh(self.hand)['is_grasped']:
                raise RuntimeError('Grasp feedback lost during lift')
            if key == 'command_id' and self.active.get('stage') in ('approach', 'descend', 'miss_retreat'):
                hand = self.fresh(self.hand)
                if hand['is_grasped'] or abs(hand['width'] - self.opening) > .001:
                    raise RuntimeError('Hand left its open position before grasp')
            if key == 'command_id':
                state = self.fresh(self.arm)
                self.peak_speed = max(self.peak_speed, max(map(abs, state['dq'])))
                if arm_feedback is not None:
                    arm_feedback(state)
            if time.monotonic() >= deadline:
                raise TimeoutError('Command completion timed out')
            self.active['cancel'].wait(.02)

    def stop_pending(self):
        for session, key in ((self.arm, 'command_id'), (self.hand, 'hand_command_id')):
            command = self.active.get(key)
            if command:
                session.stop_motion(owner=self.active['owner'], command_id=command)
                result = session.wait(command, timeout=4)
                if result['status'] not in ('succeeded', 'cancelled'):
                    raise RuntimeError(f"Pending motion stop was not confirmed ({key}, "
                                       f"status={result['status']}, error={result.get('error')})")
