"""A3 头部屏幕：SkillPilot 表情 RPC 的收尾规则与状态表情仲裁。

- ``SkillPilotFaceScreen``：``show(e_path, repeat)`` / ``clear()``，绕开量产固件
  StopEmoticon 停不掉循环的问题。
- ``FaceArbiter``：agent 状态钩子和手动 ``play`` 谁占屏幕、什么时候交回。

不依赖 ROS 2，可单独测试（tests/test_face_play.py）。
"""

from __future__ import annotations

import threading
import time
from typing import Callable

# 开发指南 v3.3 §7.10.5；实测能盖住原厂 priority 1040 的 disable_voice 画面。
PRIORITY = 440
# PlayEmoticon 的循环值；卡片对外用 0 表示循环。
ROBOT_LOOP = -1


def repeat_arg(value) -> int:
    """遍数：非负整数，0 = 循环。不用 ``int()``：它把 -0.5 截成 0（变成循环）、把 True 当 1。"""
    if isinstance(value, float) and value.is_integer():
        value = int(value)
    elif isinstance(value, str) and value.strip().isdigit():
        value = int(value)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"repeat 必须是非负整数，收到 {value!r}")
    return value


class SkillPilotFaceScreen:
    """MDU :52893 ``PlayEmoticon`` / ``StopEmoticon``。

    量产固件（A3 Ultra，2026-12-07 实测，判据是屏幕心跳 ``/aimmaster/face/heartbeat``）：
    StopEmoticon 回 code 0，但转给屏幕的停止消息不带 priority，循环表情停不下来。
    屏幕对同一文件再发 ``repeat=1`` 会播完当前一遍就停，对别的文件则立刻替换。

    所以 ``clear()`` 先换掉本卡留下的循环：配了 ``idle_e_path``（原厂平时的画面）
    就播它一遍，立刻替换、接上的原厂画面看不出切换；没配就重发同一文件一遍。
    然后再调 Stop，固件修好后它立刻生效。顺序不能反：Stop 生效时屏幕已空，重发会多播一遍。

    ``idle_hold``：空闲时循环播 ``idle_e_path``（一般是自制中性脸）、不调 Stop；
    已经停在这张脸上时 ``clear()`` 不发 RPC，免得每轮结束都重启动画。
    """

    def __init__(self, rpc, idle_e_path: str | None = None, idle_hold: bool = False):
        self.rpc = rpc
        self.idle_e_path = idle_e_path or None
        self.idle_hold = bool(idle_hold and self.idle_e_path)
        self.loop: str | None = None   # 本卡播出、还没收尾的循环文件

    def show(self, e_path: str, repeat: int) -> dict:
        response = self.rpc.play_emoticon(e_path, ROBOT_LOOP if repeat == 0 else repeat, PRIORITY)
        self.loop = e_path if repeat == 0 else None
        return {"robot_state": response.get("state")}

    def clear(self) -> dict:
        if self.idle_hold:
            if self.loop == self.idle_e_path:
                return {"robot_state": None}
            return self.show(self.idle_e_path, 0)
        if self.loop is not None:
            self.rpc.play_emoticon(self.idle_e_path or self.loop, 1, PRIORITY)
            self.loop = None   # Stop 被拒时重试只再调 Stop
        return {"robot_state": self.rpc.stop_emoticon(PRIORITY).get("state")}


class FaceArbiter:
    """头部屏幕仲裁。

    事件持一把锁逐个处理，站立检查和屏幕 RPC 都在锁内，所以机器人收到指令的顺序
    就是这里做决定的顺序（agent-core 报错那一轮会并发、无序地发出 on_error 和 on_idle）。

    - 状态钩子按 ``effects`` 播；没配的钩子不查站立、不碰屏幕。不在 MOTION 站立时跳过。
    - 手动 ``play`` 优先：``MANUAL_HOLD_SEC`` × 遍数内，状态表情和回合结束的 on_idle
      都让路；on_error 例外。
    - 同一钩子 ``THROTTLE_SEC`` 内只处理一次。
    - on_hearing（VAD）不打断思考 / 说话表情：机器人自己的声音也会触发它。
    - 报错表情固定循环显示 ``ERROR_HOLD_SEC``，到期由定时器自动交回空闲画面。
      不能只靠挡住同一轮的 on_idle：agent-core 每轮只发一次 on_idle，挡掉之后就
      没人再收尾，单次表情播完会自己回到原厂画面（2026-12-11 真机现象）。
      on_error 忽略 effects 里的 repeat —— 单次播放撑不满整个保持窗口。
    - on_idle（回合结束）只在屏幕被本卡占用时交回；说话表情在屏上时不交回 ——
      TTS 是异步动作，回合可能先说完，要等 ``release_after_speech``。
      ``idle_hold`` 时总是交回，让空闲画面回到 idle_e_path。
    - 屏幕 RPC 抛异常时状态不变，异常原样抛出。
    """

    HOOKS = ("on_kws_wakeup", "on_hearing", "on_thinking", "on_speaking", "on_error", "on_idle")
    BUSY = ("on_thinking", "on_speaking")
    THROTTLE_SEC = 0.5
    MANUAL_HOLD_SEC = 10.0
    ERROR_HOLD_SEC = 3.0

    def __init__(self, screen, effects=None, *,
                 standing: Callable[[], bool] = lambda: True,
                 clock: Callable[[], float] = time.monotonic,
                 schedule: Callable[[float, Callable[[], None]], None] | None = None):
        self.screen = screen
        self._effects = self.parse_effects(effects)
        self._standing = standing
        self._clock = clock
        self._schedule = schedule or self._start_timer
        self.error_hold_sec = self.ERROR_HOLD_SEC
        self._lock = threading.Lock()
        self.showing: str | None = None   # 屏上本卡的表情：钩子名 / "manual"；None = 已交回
        self._manual_until = 0.0
        self._error_until = 0.0
        self._last: dict[str, float] = {}
        self.speech_seq = 0               # 每次 on_speaking 加一，过期的说完事件据此作废
        self.error_seq = 0                # 每次 on_error 加一，过期的报错收尾定时器据此作废
        self.skipped = 0

    @staticmethod
    def _start_timer(delay: float, callback: Callable[[], None]) -> None:
        """后台定时器；RPC 失败只记日志，不能把异常留在 timer 线程里。"""
        def fire():
            try:
                callback()
            except Exception as exc:
                print(f"[face_play] scheduled release failed: {exc}", flush=True)
        timer = threading.Timer(delay, fire)
        timer.daemon = True
        timer.start()

    @classmethod
    def parse_effects(cls, effects) -> dict:
        """``{hook: {e_path, repeat}}`` → ``{hook: (e_path, repeat)}``；e_path 留空 = 不绑。"""
        if not isinstance(effects or {}, dict):
            raise ValueError("plugins.face_play.effects 必须是 {hook: {e_path, repeat}}")
        bound = {}
        for hook, spec in (effects or {}).items():
            if hook not in cls.HOOKS or hook == "on_idle" or not isinstance(spec, dict):
                raise ValueError(f"plugins.face_play.effects.{hook}：可配 {cls.HOOKS[:-1]}，"
                                 "值为 {e_path, repeat}")
            e_path = spec.get("e_path") or ""
            if not isinstance(e_path, str):
                raise ValueError(f"plugins.face_play.effects.{hook}.e_path 必须是字符串")
            if e_path:
                bound[hook] = (e_path, repeat_arg(spec.get("repeat", 1)))
        return bound

    def on_hook(self, hook: str) -> dict:
        if hook not in self.HOOKS:
            raise ValueError(f"face_play: 未知钩子 {hook!r}")
        with self._lock:
            if hook == "on_speaking":
                self.speech_seq += 1
            if hook == "on_idle":
                return self._turn_end()
            effect = self._effects.get(hook)
            now = self._clock()
            last = self._last.get(hook)
            if (effect is None
                    or (hook == "on_hearing" and self.showing in self.BUSY)
                    or (hook == "on_speaking" and self.showing == hook)
                    or (hook != "on_error" and now < self._manual_until)
                    or (last is not None and now - last < self.THROTTLE_SEC)
                    or not self._standing()):
                return self._skip()
            e_path, repeat = effect
            if hook == "on_error":
                repeat = 0   # 循环撑满保持窗口，避免单次播完闪回原厂画面
            result = self.screen.show(e_path, repeat)
            self._last[hook] = now
            self.showing, self._manual_until = hook, 0.0
            self._error_until = 0.0
            if hook == "on_error":
                self._error_until = now + self.error_hold_sec
                self.error_seq += 1
                self._schedule(self.error_hold_sec,
                               lambda seq=self.error_seq: self._error_expired(seq))
            return {"state": "playing", "hook": hook, **result}

    def release_after_speech(self, seq: int) -> dict:
        """TTS 说完：屏幕还是这次说话的表情就交回。``seq`` 之后又开口了就作废。"""
        with self._lock:
            if self.showing != "on_speaking" or seq != self.speech_seq:
                return self._skip()
            return self._release()

    def manual_play(self, e_path: str, repeat: int) -> dict:
        with self._lock:
            result = self.screen.show(e_path, repeat)
            self.showing, self._error_until = "manual", 0.0
            self._manual_until = self._clock() + self.MANUAL_HOLD_SEC * max(repeat, 1)
            return {"state": "playing", "e_path": e_path, "repeat": repeat, **result}

    def cancel(self) -> dict:
        with self._lock:
            return self._release()

    def info(self) -> dict:
        with self._lock:
            return {"showing": self.showing, "loop": self.screen.loop, "skipped": self.skipped,
                    "manual": self._clock() < self._manual_until}

    # -- 以下在锁内调用 -----------------------------------------------------------

    def _error_expired(self, seq: int) -> dict:
        """报错保持窗口到期：屏幕还是这次报错就交回空闲画面。

        期间又来了别的表情（思考 / 手动）或新的报错，旧定时器直接作废。
        """
        with self._lock:
            if self.showing != "on_error" or seq != self.error_seq:
                return {"state": "skipped"}
            return self._release()

    def _turn_end(self) -> dict:
        now = self._clock()
        if (self.showing == "on_speaking" or now < self._error_until
                or (self.showing == "manual" and now < self._manual_until)
                or (self.showing is None and not self.screen.idle_hold)):
            return self._skip()
        return self._release()

    def _release(self) -> dict:
        result = self.screen.clear()
        self.showing, self._manual_until, self._error_until = None, 0.0, 0.0
        return {"state": "stopped", **result}

    def _skip(self) -> dict:
        self.skipped += 1
        return {"state": "skipped"}
