"""face_play 的屏幕仲裁与 face screen seam（AgiBot A3 面部屏幕）。

两个 module：

- ``FaceArbiter``：屏幕仲裁。决定 agent 状态钩子（唤醒 / 思考 / 报错 / 回合结束）
  和手动 ``play`` / ``cancel`` 谁能占用面部屏幕、什么时候交回原厂画面。所有事件
  持同一把锁逐个处理，锁一直持有到屏幕调用返回，所以机器人收到指令的顺序和
  仲裁做决定的顺序一致。时间来自注入的 clock，站立判断来自注入的 ``standing``。
- face screen seam：``show(e_path, e_id, repeat)`` / ``clear()``。``repeat`` 用卡片
  约定（0 = 循环，``e_id=None`` = 未指定）；机器人拒绝时抛异常，仲裁不改状态。
  ``SkillPilotFaceScreen`` 是生产 adapter（MDU :52893 ``SkillPilotService``），
  测试用内存 adapter。

本文件不依赖 ROS 2，可以脱离 device.py 单独测试。
"""

from __future__ import annotations

import threading
import time
from typing import Callable

# 开发指南 v3.3 §7.10.5 要求的表情优先级（数值越小越优先；实测能盖住原厂
# 1040 优先级的 disable_voice 画面）。
PRIORITY = 440
# PlayEmoticon 用 -1 表示循环（AimMaster 平板实测请求）；卡片对外用 0。
ROBOT_LOOP_REPEAT = -1


class SkillPilotFaceScreen:
    """face screen 的生产 adapter：MDU :52893 ``PlayEmoticon`` / ``StopEmoticon``。

    固件问题（A3 Ultra，2026-12-07/08 实测，屏幕心跳 ``/aimmaster/face/heartbeat``）：
    ``StopEmoticon`` 回 code 0，但 skillpilot 转给屏幕的停止消息不带 priority，
    循环表情停不下来。屏幕对「同一文件再发一次」只改剩余遍数，当前一遍播完就
    结束；发别的文件则立刻替换，播完回原厂画面。

    所以 ``clear()`` 对本卡留下的循环表情先重发同一文件 ``repeat=1``，再调
    ``StopEmoticon``；两种固件下都对：Stop 修好以后，它会立刻停掉重发的那一遍。
    单次表情只调 ``StopEmoticon``，它自己会播完；屏幕空出来后再重发会多播一遍。
    顺序不能反：先 Stop 的话，Stop 生效的固件上屏幕已空，重发会再播一遍。

    ``rpc`` 需要提供 ``play_emoticon(e_path, e_id, repeat, priority)`` 和
    ``stop_emoticon(priority)``（device.py 的 ``A3Rpc``），拒绝时抛异常。
    """

    def __init__(self, rpc):
        self.rpc = rpc
        # 本卡最后播出、还没收尾的循环表情 {e_path, e_id}。播单次表情时清空：
        # 不同文件会立刻替换循环，同一文件会把循环改成播完即止。
        self._loop: dict | None = None

    @property
    def loop_active(self) -> bool:
        return self._loop is not None

    def show(self, e_path: str, e_id: int | None, repeat: int) -> dict:
        robot_repeat = ROBOT_LOOP_REPEAT if repeat == 0 else int(repeat)
        robot_e_id = -1 if e_id is None else int(e_id)
        response = self.rpc.play_emoticon(e_path, robot_e_id, robot_repeat, PRIORITY)
        self._loop = {"e_path": e_path, "e_id": robot_e_id} if repeat == 0 else None
        return {"robot_state": response.get("state"), "e_id": robot_e_id, "priority": PRIORITY}

    def clear(self) -> dict:
        loop = self._loop
        if loop is not None:
            self.rpc.play_emoticon(loop["e_path"], loop["e_id"], 1, PRIORITY)
            # 重发成功就清掉记录：后面的 Stop 被拒时，重试只再调 Stop，不再重发。
            self._loop = None
        response = self.rpc.stop_emoticon(PRIORITY)
        return {"robot_state": response.get("state"), "priority": PRIORITY,
                "loop_ended": loop is not None}


class FaceArbiter:
    """面部屏幕仲裁：状态钩子与手动播放谁占屏、何时交回原厂。

    规则：
      - 手动 ``manual_play`` 优先：之后的状态钩子让路，直到 ``manual_hold_sec``
        （``repeat>1`` 乘遍数，``repeat=0`` 按一遍算）到期或 ``cancel``；
        ``on_error`` 例外，打断手动模式。
      - ``on_thinking`` 等状态按 ``effects`` 配置播放；未配置的钩子只计跳过，
        不调用 ``standing``，也不碰屏幕。
      - 机器人不在站立状态时，三个状态钩子只计跳过；``on_idle`` 不受影响。
      - ``on_idle`` 在 agent-core 里每轮对话结束都会触发，只在屏幕由本卡占用时
        调 ``clear``；配置全空的部署不产生任何屏幕调用。
      - 报错表情至少保留 ``error_hold_sec``：窗口内的 ``on_idle`` 跳过。
        agent-core 并发发出同一轮的 ``on_error`` 和 ``on_idle``，到达顺序不定；
        在锁的保护下两种顺序都能把报错表情完整显示出来。
      - 同一状态钩子 500 ms 内重复只处理一次。
      - 屏幕调用抛异常时，状态、节流时间戳都不改，异常原样抛给调用方。
    """

    STATE_HOOKS = ("on_kws_wakeup", "on_thinking", "on_error")
    HOOKS = STATE_HOOKS + ("on_idle",)
    THROTTLE_SEC = 0.5
    DEFAULT_MANUAL_HOLD_SEC = 10.0
    DEFAULT_ERROR_HOLD_SEC = 3.0

    def __init__(self, screen, effects: dict | None = None, *,
                 manual_hold_sec: float = DEFAULT_MANUAL_HOLD_SEC,
                 error_hold_sec: float = DEFAULT_ERROR_HOLD_SEC,
                 standing: Callable[[], bool] = lambda: True,
                 clock: Callable[[], float] = time.monotonic):
        self._screen = screen
        self._standing = standing
        self._clock = clock
        self._effects = self._parse_effects(effects)
        self.manual_hold_sec = max(float(manual_hold_sec), 1.0)
        self.error_hold_sec = max(float(error_hold_sec), 0.0)

        self._lock = threading.Lock()
        self._manual_until: float | None = None  # 手动模式截止时间；None = 不在手动模式
        self._last_play: dict[str, float] = {}   # hook_id -> 上次播放时间（节流）
        self._skipped = 0
        self._screen_owned = False                # 屏幕上是否有本卡播出、未交回的表情
        self._error_hold_until = 0.0

    @classmethod
    def from_config(cls, screen, config: dict | None, **kwargs) -> "FaceArbiter":
        """按 ``plugins.face_play`` 配置段构造。"""
        config = config or {}
        return cls(screen, config.get("effects"),
                   manual_hold_sec=config.get("manual_hold_sec", cls.DEFAULT_MANUAL_HOLD_SEC),
                   error_hold_sec=config.get("error_hold_sec", cls.DEFAULT_ERROR_HOLD_SEC),
                   **kwargs)

    @classmethod
    def _parse_effects(cls, effects) -> dict:
        """校验 effects，返回 {hook_id: (e_path, repeat)}；只收已绑定的状态钩子。"""
        effects = effects or {}
        if not isinstance(effects, dict):
            raise ValueError("plugins.face_play.effects 必须是 {hook: {e_path, repeat}} 的映射")
        bound = {}
        for hook_id, spec in effects.items():
            if hook_id not in cls.HOOKS:
                raise ValueError(f"plugins.face_play.effects 未知状态 {hook_id!r}")
            if not isinstance(spec, dict):
                raise ValueError(f"plugins.face_play.effects[{hook_id!r}] 必须是 {{e_path, repeat}}")
            if hook_id == "on_idle":
                if spec.get("e_path"):
                    raise ValueError("plugins.face_play.effects['on_idle'] 只支持 cancel，不应配置 e_path")
                continue
            repeat = spec.get("repeat")
            if repeat is None:
                repeat = 1
            if isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 0:
                raise ValueError(f"plugins.face_play.effects[{hook_id!r}] repeat 必须是非负整数")
            e_path = spec.get("e_path")
            if e_path is not None and not isinstance(e_path, str):
                raise ValueError(f"plugins.face_play.effects[{hook_id!r}] e_path 必须是字符串")
            # 空字符串是配置模板里的占位写法，等于不绑这个状态。
            if e_path:
                bound[hook_id] = (e_path, repeat)
        return bound

    # -- interface ---------------------------------------------------------------------

    def on_hook(self, hook_id: str) -> dict:
        """处理 agent 状态钩子，返回本次结果（``state`` 为 playing / stopped / skipped）。"""
        if hook_id not in self.HOOKS:
            raise ValueError(f"face_play effect 未知 hook {hook_id!r}")
        if hook_id == "on_idle":
            with self._lock:
                return self._turn_end()
        effect = self._effects.get(hook_id)
        # 站立判断是一次机器人 RPC，放在锁外，只对已绑定的钩子做。
        if effect is None or not self._standing():
            return self._skip()
        e_path, repeat = effect
        with self._lock:
            now = self._clock()
            in_manual = self._manual_until is not None and now <= self._manual_until
            if in_manual and hook_id != "on_error":
                # 手动模式仍有效，状态钩子让路；on_error 例外，打断手动模式。
                self._skipped += 1
                return {"state": "skipped"}
            last = self._last_play.get(hook_id)
            if last is not None and now - last < self.THROTTLE_SEC:
                self._skipped += 1
                return {"state": "skipped"}
            result = self._screen.show(e_path, None, repeat)
            self._manual_until = None  # 到期的手动模式，或被报错打断
            self._last_play[hook_id] = now
            self._screen_owned = True
            self._error_hold_until = (now + self.error_hold_sec
                                      if hook_id == "on_error" else 0.0)
            return {"state": "playing", "e_path": e_path, "repeat": repeat, **result}

    def manual_play(self, e_path: str, e_id: int | None = None, repeat: int = 1) -> dict:
        """手动播放（skill 调 ``play``），之后状态钩子让路。``repeat=0`` 为循环。"""
        repeat = int(repeat)
        if repeat < 0:
            raise ValueError("repeat 必须是非负整数")
        with self._lock:
            result = self._screen.show(e_path, e_id, repeat)
            self._manual_until = self._clock() + self.manual_hold_sec * max(repeat, 1)
            self._screen_owned = True
            self._error_hold_until = 0.0
            return {"state": "playing", "e_path": e_path, "repeat": repeat,
                    "mode": "manual", **result}

    def cancel(self) -> dict:
        """停掉本卡的表情并退出手动模式（不看屏幕占用，总会调用 ``clear``）。"""
        with self._lock:
            return self._release()

    def info(self) -> dict:
        with self._lock:
            manual = self._manual_until is not None and self._clock() <= self._manual_until
            return {"manual": manual,
                    "skipped": self._skipped,
                    "screen_owned": self._screen_owned,
                    "manual_hold_sec": self.manual_hold_sec,
                    "error_hold_sec": self.error_hold_sec}

    # -- internals (call with the lock held) ---------------------------------------------

    def _skip(self) -> dict:
        with self._lock:
            self._skipped += 1
        return {"state": "skipped"}

    def _turn_end(self) -> dict:
        if self._clock() < self._error_hold_until or not self._screen_owned:
            self._skipped += 1
            return {"state": "skipped"}
        return self._release()

    def _release(self) -> dict:
        result = self._screen.clear()
        self._manual_until = None
        self._screen_owned = False
        self._error_hold_until = 0.0
        return {"state": "stopped", "is_stop": True, **result}
