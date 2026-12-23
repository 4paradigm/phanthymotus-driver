"""Contact and support detection for the guarded place descent.

The preferred signal is ``O_F_ext_hat_K``: libfranka's read-only external
wrench estimate in the robot base frame.  The placement criterion is the
change of the force component along the table normal, divided by the object
weight measured after lift.  For very light objects the force signal can be
smaller than the estimator noise, so the detector falls back to the joint
impedance deflection ``q_d - q`` along the planned descent direction.
"""

# =============================================================================
# 文件：franka/fr3/pick_place/contact.py   【本次新增】
# 作用：放置阶段的"桌面承重检测"。首选信号是 libfranka 的只读外力估计 O_F_ext_hat_K
#       （基座系），判据是"沿桌面法向的力增量 / 抓取后测得的物体重量"；
#       物体太轻时力信号低于噪声，自动改看关节阻抗偏折 q_d - q。
#
# 主要定义：
#   DetectionError(RuntimeError)                  信号缺失或格式非法
#   _finite_vector(values, length, name) -> list  校验定长有限数向量
#   SupportDetector(weight_n, normal, *, alpha=.9, contact_min_n=2, debounce=4, force_sign=1)
#       tare(state)     -> None     记录起始外力 f0，置 tared=True，清零计数
#       update(state)   -> (hit, support_n, ratio)
#                                    功能：support=(F-f0)·n；连续 debounce 帧 ≥ alpha·W 才算命中
#   FollowingErrorDetector(threshold_rad, *, debounce=4)
#       set_direction(start, end)   下降方向单位向量
#       tare(state) / update(state) 记录并比较 q_d-q 在下降方向的投影
#   PlacementDetector(weight_n, normal, *, alpha, contact_min_n, debounce, force_sign, following_error_deg)
#       功能：门面。构造时按重量选通道（'support' / 'following'），对外暴露
#             set_direction / tare / tared / update / hit / last_ratio / target_n
#       注意：tare 只在整段放置下降开始前做一次（tared 为真后不重复），否则每段
#             5 mm 重新清零会把已转移到桌面的支撑力抹掉，轻落永远检测不到。
#
# 上游调用本文件的：pick_place/__init__.py（run_transfer 构造并传给 move_remote）、
#                   remote_execution.py（move_remote 内 update）。
# 本文件调用的：无（纯计算，不碰硬件/网络）。
# =============================================================================

from __future__ import annotations

import math
import numbers


class DetectionError(RuntimeError):
    """The requested contact signal is unavailable or malformed."""


def _finite_vector(values, length, name):
    if isinstance(values, (str, bytes)):
        raise DetectionError(f'{name} must contain {length} finite numbers')
    try:
        values = list(values)
    except TypeError:
        raise DetectionError(f'{name} must contain {length} finite numbers') from None
    if (len(values) != length
            or any(isinstance(v, bool) or not isinstance(v, numbers.Real)
                   or not math.isfinite(v) for v in values)):
        raise DetectionError(f'{name} must contain {length} finite numbers')
    return [float(v) for v in values]


class SupportDetector:
    """Detect the fraction of object weight carried by the table."""

    def __init__(self, weight_n, normal, *, alpha=.9, contact_min_n=2.,
                 debounce=4, force_sign=1.):
        if (isinstance(weight_n, bool) or not isinstance(weight_n, (int, float))
                or not math.isfinite(weight_n) or weight_n <= 0):
            raise DetectionError('Object weight must be finite and positive')
        normal = _finite_vector(normal, 3, 'Table normal')
        length = math.sqrt(sum(v * v for v in normal))
        if abs(length - 1.) > 1e-3:
            raise DetectionError('Table normal must be a unit vector')
        if (isinstance(alpha, bool) or not isinstance(alpha, (int, float))
                or not .5 <= alpha <= 1.):
            raise DetectionError('Support alpha must be in [0.5, 1]')
        if (isinstance(contact_min_n, bool) or not isinstance(contact_min_n, (int, float))
                or not math.isfinite(contact_min_n) or contact_min_n <= 0):
            raise DetectionError('Contact minimum force must be positive')
        if type(debounce) is not int or not 1 <= debounce <= 20:
            raise DetectionError('Support debounce must be an integer in [1, 20]')
        if force_sign not in (-1., 1.):
            raise DetectionError('Force sign must be +1 or -1')
        self.weight_n = float(weight_n)
        self.normal = normal
        self.alpha = float(alpha)
        self.contact_min_n = float(contact_min_n)
        self.debounce = debounce
        self.force_sign = float(force_sign)
        # Light objects cannot reach a 2 N floor; use 50-95% of their measured
        # weight instead of a threshold above their entire weight.
        self.mode = 'support' if self.weight_n >= self.contact_min_n else 'light'
        if self.mode == 'support':
            self.target_n = self.alpha * self.weight_n
        else:
            self.target_n = min(max(.5 * self.weight_n, .25), .95 * self.weight_n)
        self.f0 = None
        self.tared = False
        self.hits = 0
        self.last_support_n = 0.
        self.last_ratio = 0.

    def tare(self, state):
        wrench = state.get('O_F_ext_hat_K')
        if wrench is None:
            raise DetectionError('O_F_ext_hat_K is missing; rebuild native with external_wrench')
        self.f0 = _finite_vector(wrench, 6, 'O_F_ext_hat_K')[:3]
        self.tared = True
        self.hits = 0
        self.last_support_n = 0.
        self.last_ratio = 0.

    def update(self, state):
        if self.f0 is None:
            raise DetectionError('Support detector was not tared')
        wrench = state.get('O_F_ext_hat_K')
        if wrench is None:
            raise DetectionError('O_F_ext_hat_K disappeared during descent')
        force = _finite_vector(wrench, 6, 'O_F_ext_hat_K')[:3]
        delta = [force[i] - self.f0[i] for i in range(3)]
        support = self.force_sign * sum(delta[i] * self.normal[i] for i in range(3))
        self.last_support_n = support
        self.last_ratio = support / self.weight_n if self.weight_n > .1 else 0.
        # 取绝对值判接触：O_F_ext_hat_K 的符号随姿态翻转是不可靠的（实测同一段下探里
        # 沿法向读数会从 −7 N 漂到 −27 N），但"被挡住"一定会让|增量|突然变大。
        # 参考点在每段 5 mm 起点重取，所以这个增量是局部的、不含姿态偏置。
        hit = abs(support) >= self.target_n
        self.hits = self.hits + 1 if hit else 0
        return self.hits >= self.debounce, support, self.last_ratio


class FollowingErrorDetector:
    """Fallback for light objects: joint impedance deflection along descent."""

    def __init__(self, threshold_rad, *, debounce=4):
        if (isinstance(threshold_rad, bool) or not isinstance(threshold_rad, (int, float))
                or not math.isfinite(threshold_rad) or threshold_rad <= 0):
            raise DetectionError('Following-error threshold must be positive')
        if type(debounce) is not int or not 1 <= debounce <= 20:
            raise DetectionError('Following-error debounce must be an integer in [1, 20]')
        self.threshold_rad = float(threshold_rad)
        self.debounce = debounce
        self.direction = None
        self.e0 = None
        self.tared = False
        self.hits = 0
        self.last_error_rad = 0.
        self.last_ratio = 0.

    def set_direction(self, start, end):
        start = _finite_vector(start, 7, 'Descent start joints')
        end = _finite_vector(end, 7, 'Descent end joints')
        delta = [b - a for a, b in zip(start, end)]
        length = math.sqrt(sum(value * value for value in delta))
        if length < 1e-9:
            raise DetectionError('Descent joint direction is too small to normalize')
        self.direction = [value / length for value in delta]

    def tare(self, state):
        if self.direction is None:
            raise DetectionError('Following-error direction was not configured')
        q = _finite_vector(state.get('q'), 7, 'q')
        q_d = _finite_vector(state.get('q_d'), 7, 'q_d')
        self.e0 = [desired - actual for desired, actual in zip(q_d, q)]
        self.tared = True
        self.hits = 0
        self.last_error_rad = 0.
        self.last_ratio = 0.

    def update(self, state):
        if self.e0 is None or self.direction is None:
            raise DetectionError('Following-error detector was not tared')
        q = _finite_vector(state.get('q'), 7, 'q')
        q_d = _finite_vector(state.get('q_d'), 7, 'q_d')
        error = [desired - actual for desired, actual in zip(q_d, q)]
        delta = [error[i] - self.e0[i] for i in range(7)]
        projected = sum(delta[i] * self.direction[i] for i in range(7))
        self.last_error_rad = projected
        self.last_ratio = projected / self.threshold_rad
        hit = projected >= self.threshold_rad
        self.hits = self.hits + 1 if hit else 0
        return self.hits >= self.debounce, projected, self.last_ratio


class PlacementDetector:
    """Choose support-force detection or the light-object fallback."""

    def __init__(self, weight_n, normal, *, alpha=.9, contact_min_n=2.,
                 debounce=4, force_sign=1., following_error_deg=.2):
        self.weight_n = float(weight_n)
        self.contact_min_n = float(contact_min_n)
        self.debounce = debounce
        self.mode = 'support' if self.weight_n >= self.contact_min_n else 'following'
        self._detector = (SupportDetector(self.weight_n, normal, alpha=alpha,
                                          contact_min_n=contact_min_n,
                                          debounce=debounce, force_sign=force_sign)
                          if self.mode == 'support'
                          else FollowingErrorDetector(math.radians(following_error_deg),
                                                      debounce=debounce))
        # 跟随误差模式下仍然并行喂一个力检测器：它不参与判定，只用来打过载保护
        # 和探针日志。柔顺控制下"被挡住"几乎不产生关节滞后（实测全程 0.016~0.038°），
        # 但外力估计会涨到 20 N 以上——那才是能提前刹车的量。
        self.monitor = (None if self.mode == 'support'
                        else SupportDetector(self.weight_n, normal, alpha=alpha,
                                             contact_min_n=contact_min_n,
                                             debounce=debounce, force_sign=force_sign))
        self.monitor_ok = self.monitor is not None

    @property
    def target_n(self):
        return getattr(self._detector, 'target_n', None)

    @property
    def tared(self):
        """True once a baseline exists; callers tare once per placement, not per step."""
        return bool(getattr(self._detector, 'tared', False))

    @property
    def threshold_deg(self):
        """Angle threshold of the following-error channel, for logging."""
        return math.degrees(self._detector.threshold_rad) if self.mode == 'following' else None

    @property
    def last_support_n(self):
        return getattr(self._detector, 'last_support_n', 0.)

    @property
    def monitor_n(self):
        """Force-channel reading even when the verdict comes from the following channel."""
        if self.monitor is None:
            return self.last_support_n
        return self.monitor.last_support_n if self.monitor_ok else 0.

    @property
    def last_error_rad(self):
        return getattr(self._detector, 'last_error_rad', 0.)

    @property
    def last_ratio(self):
        return self._detector.last_ratio

    @property
    def hit(self):
        return self._detector.hits >= self._detector.debounce

    def set_direction(self, start, end):
        if self.mode == 'following':
            self._detector.set_direction(start, end)

    def tare(self, state):
        self._detector.tare(state)
        if self.monitor is not None:
            try:
                self.monitor.tare(state)
                self.monitor_ok = True
            except DetectionError:
                # 监视通道拿不到外力就只是少了保护，不该让判定通道跟着失败。
                self.monitor_ok = False

    def update(self, state):
        result = self._detector.update(state)
        if self.monitor is not None and self.monitor_ok:
            try:
                self.monitor.update(state)
            except DetectionError:
                self.monitor_ok = False
        return result
