"""A3 头部屏幕：SkillPilot 表情 RPC 的收尾规则与状态表情仲裁。

- ``SkillPilotFaceScreen``：``show(e_path, repeat)`` / ``clear()``，绕开量产固件
  StopEmoticon 停不掉循环的问题。
- ``FaceArbiter``：agent 状态钩子和手动 ``play`` 谁占屏幕、什么时候交回。
- ``FaceWatchdog``：屏幕掉回原厂空闲画面时，把仲裁认为该显示的脸播回去
  （只在 ``idle_hold`` 时启用，心跳来自 MDU MQTT ``/aimmaster/face/heartbeat``）。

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
# 屏幕心跳（AimRT 经 MDU MQTT 转发，0.1–0.2 s 一条）。原厂内部协议，开发指南没写；
# 字段按 A3 Ultra 实测：2 = 当前文件路径，6 = 当前画面的优先级。原厂空闲画面
# （current_style/disable_voice）是 1040，本卡的表情是 440（2026-12-08/11 抓包）。
HEARTBEAT_TOPIC = "/channel/%2Faimmaster%2Fface%2Fheartbeat/pb%3Aaimdk.protocol.HFAHeartbeat"
FACTORY_IDLE_PRIORITY = 1040


def protobuf_fields(data: bytes) -> dict:
    """顶层 protobuf 字段 ``{编号: 值}``（varint 为 int，长度前缀为 bytes）。

    心跳只用两个标量字段，自己解码就不必依赖 AimDK 的生成代码。
    """
    fields, i = {}, 0

    def varint():
        nonlocal i
        value = shift = 0
        while True:
            if i >= len(data):
                raise ValueError("truncated varint")
            b = data[i]
            i += 1
            value |= (b & 0x7F) << shift
            if not b & 0x80:
                return value
            shift += 7

    while i < len(data):
        key = varint()
        number, wire = key >> 3, key & 7
        if wire == 0:
            fields[number] = varint()
        elif wire == 2:
            size = varint()
            if i + size > len(data):
                raise ValueError("truncated field")
            fields[number] = data[i:i + size]
            i += size
        elif wire in (1, 5):
            i += 8 if wire == 1 else 4
        else:
            raise ValueError(f"unsupported wire type {wire}")
    return fields


def heartbeat_priority(payload: bytes) -> int | None:
    """心跳 protobuf 里当前画面的优先级；没有该字段时返回 None。"""
    value = protobuf_fields(payload).get(6)
    return value if isinstance(value, int) else None


def repeat_arg(value) -> int:
    """遍数：非负整数，0 = 循环。不用 ``int()``：它把 -0.5 截成 0（变成循环）、把 True 当 1。"""
    if isinstance(value, float) and value.is_integer():
        value = int(value)
    elif isinstance(value, str) and value.strip().isdigit():
        value = int(value)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"repeat 必须是非负整数，收到 {value!r}")
    return value


def _start_timer(delay: float, callback: Callable[[], None]) -> None:
    """后台定时器；RPC 失败只记日志，不能把异常留在 timer 线程里。"""
    def fire():
        try:
            callback()
        except Exception as exc:
            print(f"[face_play] scheduled screen call failed: {exc}", flush=True)
    timer = threading.Timer(delay, fire)
    timer.daemon = True
    timer.start()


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

    切换动画（``transitions``，可选）：固件换文件是硬切，而且每换一个文件约三成概率有一次
    ≥ 0.2 s 的加载（A3 屏幕心跳实测），所以一次换脸只换两个文件：过渡段 → 目标。过渡段
    ``<源>_to_<目标>_NN`` 和两张脸同目录并列，从源脸循环第 NN 段相位的姿势直接变到目标
    第 0 帧（``scripts/a3/make_faces_v6.py``）。``show`` 按当前播放到的相位挑一段：过渡段
    同步发（被拒时原样抛出、状态不变），目标在过渡段结束时定时接上，任何新的换脸都会
    作废没接上的目标。过渡段末尾带 ``TRANSITION_TAIL_SEC`` 的静止尾巴，目标在尾巴之前
    接上，固件稍晚切也不会露出原厂画面。返回值的 ``lead_s`` 是目标第 0 帧开始前的过渡
    时长。``transitions(当前, 目标)`` 返回 None 或 ``{"loop_sec": 当前脸循环秒数,
    "bridges": [(路径, 秒), ...]}``（按相位排列）。
    """

    TRANSITION_TAIL_SEC = 0.2

    def __init__(self, rpc, idle_e_path: str | None = None, idle_hold: bool = False, *,
                 transitions: Callable[[str, str], dict | None] | None = None,
                 clock: Callable[[], float] = time.monotonic,
                 schedule: Callable[[float, Callable[[], None]], None] | None = None):
        self.rpc = rpc
        self.idle_e_path = idle_e_path or None
        self.idle_hold = bool(idle_hold and self.idle_e_path)
        self.loop: str | None = None   # 本卡播出、还没收尾的循环文件
        self._transitions = transitions or (lambda _current, _target: None)
        self._clock = clock
        self._schedule = schedule or _start_timer
        self._current: str | None = None   # 屏上本卡的目标脸（循环或单次）
        self._since = 0.0                  # 目标脸第 0 帧开始的时刻（含过渡提前量）
        self._gen = 0                      # 每次换脸加一，作废还没接上的过渡步骤

    def show(self, e_path: str, repeat: int) -> dict:
        now = self._clock()
        target_repeat = ROBOT_LOOP if repeat == 0 else repeat
        steps = [step for step in (self._bridge(now, e_path),) if step]
        chain = [(path, 1) for path, _ in steps] + [(e_path, target_repeat)]
        response = self.rpc.play_emoticon(chain[0][0], chain[0][1], PRIORITY)
        self._gen += 1
        gen, at = self._gen, 0.0
        for (_, seconds), (path, rep) in zip(steps, chain[1:]):
            at += seconds
            self._schedule(at, lambda path=path, rep=rep: self._step(gen, path, rep))
        self.loop = e_path if repeat == 0 else None
        self._current, self._since = e_path, now + at
        return {"robot_state": response.get("state"), "lead_s": at}

    def clear(self) -> dict:
        if self.idle_hold:
            if self.loop == self.idle_e_path:
                return {"robot_state": None}
            return self.show(self.idle_e_path, 0)
        self._gen += 1
        self._current = None
        if self.loop is not None:
            self.rpc.play_emoticon(self.idle_e_path or self.loop, 1, PRIORITY)
            self.loop = None   # Stop 被拒时重试只再调 Stop
        return {"robot_state": self.rpc.stop_emoticon(PRIORITY).get("state")}

    def reassert(self) -> dict | None:
        """屏幕被别人清回原厂画面后，把本卡的循环（空闲时是 idle_e_path）重新播上。

        直接播目标、不走过渡：屏幕上已经是原厂画面，没有可以衔接的姿势。没有循环、
        也没开 idle_hold 时返回 None：那时原厂画面就是该显示的画面。
        """
        path = self.loop or (self.idle_e_path if self.idle_hold else None)
        if path is None:
            return None
        response = self.rpc.play_emoticon(path, ROBOT_LOOP, PRIORITY)
        self._gen += 1
        self.loop, self._current, self._since = path, path, self._clock()
        return {"robot_state": response.get("state"), "lead_s": 0.0}

    def _step(self, gen: int, path: str, repeat: int) -> None:
        if gen == self._gen:   # 期间又换了脸：这一步作废
            self.rpc.play_emoticon(path, repeat, PRIORITY)

    def _bridge(self, now: float, target: str):
        """当前脸按播放相位到目标的过渡段 (路径, 秒)；没有就 None（硬切）。"""
        if not self._current or self._current == target:
            return None
        info = self._transitions(self._current, target) or {}
        bridges, loop_sec = info.get("bridges") or [], info.get("loop_sec") or 0
        if not bridges or loop_sec <= 0:
            return None
        elapsed = max(now - self._since, 0.0)   # 还在上一段过渡里：按第 0 帧算
        if self._current != self.loop and elapsed >= loop_sec:
            return None                          # 单次表情已经播完，屏上不是它了
        step = loop_sec / len(bridges)
        return bridges[int(round((elapsed % loop_sec) / step)) % len(bridges)]


class FaceArbiter:
    """头部屏幕仲裁。

    事件持一把锁逐个处理，站立检查和屏幕 RPC 都在锁内，所以机器人收到指令的顺序
    就是这里做决定的顺序（agent-core 报错那一轮会并发、无序地发出 on_error 和 on_idle）。

    - 状态钩子按 ``effects`` 播；没配的钩子不查站立、不碰屏幕。不在 MOTION 站立时跳过。
    - 手动 ``play`` 优先：``MANUAL_HOLD_SEC`` × 遍数内，状态表情和回合结束的 on_idle
      都让路；on_error 例外。
    - 同一钩子 ``THROTTLE_SEC`` 内只处理一次。
    - on_hearing（VAD）不打断思考 / 说话表情：机器人自己的声音也会触发它。
    - 报错表情固定循环显示 ``ERROR_HOLD_SEC``，到期由定时器收尾：还在说话就换成
      说话表情，否则交回空闲画面。tts 卡 speak 带 ``error`` 时，说话开头也走这条
      （先报错、再说话）。
      不能只靠挡住同一轮的 on_idle：agent-core 每轮只发一次 on_idle，挡掉之后就
      没人再收尾，单次表情播完会自己回到原厂画面（2026-12-11 真机现象）。
      on_error 忽略 effects 里的 repeat —— 单次播放撑不满整个保持窗口。
    - on_idle（回合结束）只在屏幕被本卡占用时交回；说话表情在屏上时不交回 ——
      TTS 是异步动作，回合可能先说完，要等 ``release_after_speech``。
      ``idle_hold`` 时总是交回，让空闲画面回到 idle_e_path。
    - 有限遍数的表情（状态钩子配 repeat ≥ 1、手动 play）按表情库时长挂定时器，
      提前 ``HANDBACK_EARLY_SEC`` 交回（换文件立刻替换，尾巴看不出来）；否则单次表情
      播完，固件自己回原厂画面，仲裁还以为它在屏上。
    - 同一个单次表情还没播完时不重发：固件对同一文件再发 ``repeat=1`` 不会重播，
      只是「播完这一遍就停」，而定时器会按重发时刻往后推，中间露出原厂画面
      （A3 实测：VAD 每隔几秒触发一次 on_hearing，wake_up 播到第 8 s 掉回原厂）。
    - ``restore``（看门狗）：屏幕掉回原厂空闲画面时，循环表情重播、单次表情直接交回。
    - 屏幕 RPC 抛异常时状态不变，异常原样抛出。
    """

    HOOKS = ("on_kws_wakeup", "on_hearing", "on_thinking", "on_speaking", "on_error", "on_idle")
    # 这些表情在屏上时 on_hearing 不生效；机器人自己在说话时也不生效（VAD 会听到自己）。
    BUSY = ("on_thinking", "on_speaking", "on_error")
    THROTTLE_SEC = 0.5
    MANUAL_HOLD_SEC = 10.0
    ERROR_HOLD_SEC = 3.0
    HANDBACK_EARLY_SEC = 0.3

    def __init__(self, screen, effects=None, *,
                 standing: Callable[[], bool] = lambda: True,
                 clock: Callable[[], float] = time.monotonic,
                 schedule: Callable[[float, Callable[[], None]], None] | None = None,
                 duration_of: Callable[[str], float | None] = lambda _path: None):
        self.screen = screen
        self._effects = self.parse_effects(effects)
        self._standing = standing
        self._clock = clock
        self._schedule = schedule or self._start_timer
        self._duration_of = duration_of   # 表情文件 → 一遍的秒数（表情库）；未知为 None
        self.error_hold_sec = self.ERROR_HOLD_SEC
        self._lock = threading.Lock()
        self.showing: str | None = None   # 屏上本卡的表情：钩子名 / "manual"；None = 已交回
        self._manual_until = 0.0
        self._error_until = 0.0
        self._last: dict[str, float] = {}
        self.speech_seq = 0               # 每次 on_speaking 加一，过期的说完事件据此作废
        self.error_seq = 0                # 每次 on_error 加一，过期的报错收尾定时器据此作废
        self.show_seq = 0                 # 每次换脸 / 交回加一，过期的播完定时器据此作废
        self._looping = False             # 屏上本卡的表情是否循环
        self._speaking = False            # on_speaking 之后、这句话说完之前
        self._single: tuple[str, float] | None = None   # 屏上单次表情 (文件, 预计播完时刻)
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

    def on_hook(self, hook: str, *, error: bool = False) -> dict:
        """处理状态钩子。``error``：tts 卡 speak 带了 error（这句话在报告失败），
        on_speaking 先按 on_error 显示，保持窗口到期后再换成说话表情。"""
        if hook not in self.HOOKS:
            raise ValueError(f"face_play: 未知钩子 {hook!r}")
        with self._lock:
            if hook == "on_speaking":
                self.speech_seq += 1
                # 没配说话 / 报错表情时不记「在说话」：默认配置下 on_idle 照旧直接跳过。
                self._speaking = bool(self._effects.get("on_speaking")
                                      or (error and self._effects.get("on_error")))
                if error and "on_error" in self._effects:
                    hook = "on_error"
            if hook == "on_idle":
                return self._turn_end()
            effect = self._effects.get(hook)
            now = self._clock()
            last = self._last.get(hook)
            if (effect is None
                    or (hook == "on_hearing" and (self.showing in self.BUSY or self._speaking))
                    or (hook == "on_speaking" and self.showing == hook)
                    or (hook != "on_error" and now < self._manual_until)
                    or (last is not None and now - last < self.THROTTLE_SEC)
                    or not self._standing()):
                return self._skip()
            e_path, repeat = effect
            if hook == "on_error":
                repeat = 0   # 循环撑满保持窗口，避免单次播完闪回原厂画面
            elif repeat and self._single_running(e_path, now):
                return self._skip()   # 重发只会让它提前停，原定时器照旧
            result = self.screen.show(e_path, repeat)
            self._last[hook] = now
            self._shown(hook, repeat)
            self._manual_until = 0.0
            if hook == "on_error":
                self._error_until = now + self.error_hold_sec
                self.error_seq += 1
                self._schedule(self.error_hold_sec,
                               lambda seq=self.error_seq: self._error_expired(seq))
            elif hook != "on_speaking":   # 说话表情由「说完」收尾，不按时长
                self._expire_after(e_path, repeat, result.get("lead_s") or 0.0)
            return {"state": "playing", "hook": hook, **result}

    @property
    def speaking(self) -> bool:
        """on_speaking 之后、这句话说完之前（不论屏上是说话脸还是报错脸）。"""
        return self._speaking

    def release_after_speech(self, seq: int) -> dict:
        """TTS 说完：屏幕还是这次说话的表情就交回。``seq`` 之后又开口了就作废。"""
        with self._lock:
            if seq != self.speech_seq:
                return self._skip()
            self._speaking = False
            if self.showing != "on_speaking":   # 例如报错表情还在保持窗口里，到期再收
                return self._skip()
            return self._release()

    def manual_play(self, e_path: str, repeat: int, duration_s: float | None = None) -> dict:
        """手动播放。``duration_s``：有限遍数的总时长（表情库算出），到点交回。"""
        with self._lock:
            result = self.screen.show(e_path, repeat)
            self._shown("manual", repeat)
            now = self._clock()
            lead = result.get("lead_s") or 0.0   # 先播的过渡片段
            self._manual_until = now + lead + self.MANUAL_HOLD_SEC * max(repeat, 1)
            if repeat and duration_s:
                self._single = (e_path, now + lead + duration_s)
                self._schedule(lead + self._handback_delay(duration_s),
                               lambda seq=self.show_seq: self._play_expired(seq))
            return {"state": "playing", "e_path": e_path, "repeat": repeat, **result}

    def start_idle(self) -> dict:
        """驱动启动：开了 idle_hold 就先把空闲脸播上，不等第一个钩子。"""
        with self._lock:
            if self.showing is not None:
                return self._skip()
            result = self.screen.reassert()
            return self._skip() if result is None else {"state": "idle_shown", **result}

    def restore(self) -> dict:
        """看门狗：屏幕掉回了原厂空闲画面。循环表情（含空闲脸）重播；
        单次 / 手动有限遍数的表情已经被清掉了，直接交回。"""
        with self._lock:
            if self.showing is not None and not self._looping:
                return self._release()
            result = self.screen.reassert()
            return self._skip() if result is None else {"state": "restored", **result}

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
            speaking = self._effects.get("on_speaking")
            if self._speaking and speaking:   # 报错的话还没说完：换成说话表情
                e_path, repeat = speaking
                result = self.screen.show(e_path, repeat)
                self._shown("on_speaking", repeat)
                self._error_until = 0.0
                return {"state": "playing", "hook": "on_speaking", **result}
            return self._release()

    def _play_expired(self, seq: int) -> dict:
        """有限遍数的表情播完了：期间没换过脸就交回。"""
        with self._lock:
            if seq != self.show_seq or self.showing is None:
                return {"state": "skipped"}
            return self._release()

    def _expire_after(self, e_path: str, repeat: int, lead: float = 0.0) -> None:
        """有限遍数的表情播完交回。``lead``：目标脸开播前的过渡片段时长。"""
        if repeat < 1:
            return
        seconds = self._duration_of(e_path)
        if seconds:
            self._single = (e_path, self._clock() + lead + seconds * repeat)
            self._schedule(lead + self._handback_delay(seconds * repeat),
                           lambda seq=self.show_seq: self._play_expired(seq))

    def _handback_delay(self, total: float) -> float:
        return max(total - self.HANDBACK_EARLY_SEC, total / 2)

    def _single_running(self, e_path: str, now: float) -> bool:
        return (self._single is not None and self._single[0] == e_path
                and self.showing is not None and not self._looping and now < self._single[1])

    def _shown(self, showing: str, repeat: int) -> None:
        self.showing, self._looping = showing, repeat == 0 or showing == "on_error"
        self._error_until = 0.0
        self._single = None
        self.show_seq += 1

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
        self._looping = False
        self._single = None
        self.show_seq += 1
        return {"state": "stopped", **result}

    def _skip(self) -> dict:
        self.skipped += 1
        return {"state": "skipped"}


class FaceWatchdog:
    """屏幕掉回原厂空闲画面时调 ``arbiter.restore()``。

    只认原厂空闲画面这一档（优先级 ``FACTORY_IDLE_PRIORITY``）：别的程序用更高
    优先级播的表情（原厂提示等）不碰。原厂画面要连续出现 ``DEBOUNCE_SEC`` 才算，
    避开切换瞬间；两次补播至少隔 ``COOLDOWN_SEC``，不和固件来回拉锯。
    """

    DEBOUNCE_SEC = 0.3
    COOLDOWN_SEC = 2.0

    def __init__(self, arbiter: FaceArbiter, clock: Callable[[], float] = time.monotonic):
        self.arbiter = arbiter
        self._clock = clock
        self._since: float | None = None
        self._last_restore = float("-inf")
        self.restores = 0

    def on_priority(self, priority: int | None) -> dict | None:
        now = self._clock()
        if priority != FACTORY_IDLE_PRIORITY:
            self._since = None
            return None
        if self._since is None:
            self._since = now
            return None
        if now - self._since < self.DEBOUNCE_SEC or now - self._last_restore < self.COOLDOWN_SEC:
            return None
        self._since, self._last_restore = None, now
        result = self.arbiter.restore()
        if result.get("state") != "skipped":
            self.restores += 1
        return result


class HeartbeatSubscriber:
    """订阅 MDU MQTT 上的屏幕心跳，把优先级交给 ``on_priority``（paho-mqtt）。

    帧格式同 skill_state：AimRT 序列化标签 + 元数据 + protobuf。解析失败、断线
    只限频记日志，不影响卡片其他功能。
    """

    LOG_INTERVAL_S = 60.0

    def __init__(self, host: str, on_priority: Callable[[int | None], object]):
        import paho.mqtt.client as mqtt
        from uuid import uuid4
        try:
            from .skill_state import protobuf_payload
        except ImportError:
            from skill_state import protobuf_payload
        self._unwrap = protobuf_payload

        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"a3-face-watchdog-{uuid4().hex[:12]}")
        self.client.on_connect = self._connected
        self.client.on_message = self._receive
        self.host = host
        self._on_priority = on_priority
        self._errors = 0
        self._logged_at = float("-inf")

    def start(self) -> None:
        self.client.connect_async(self.host, 1883, keepalive=10)
        self.client.loop_start()

    def close(self) -> None:
        self.client.disconnect()
        self.client.loop_stop()

    def _connected(self, client, _userdata, _flags, reason, _properties):
        if reason.is_failure:
            print(f"[face_play] heartbeat MQTT connection rejected: {reason}", flush=True)
            return
        rc, _ = client.subscribe(HEARTBEAT_TOPIC, qos=0)
        if rc:
            print(f"[face_play] heartbeat subscribe failed: {rc}", flush=True)

    def _receive(self, _client, _userdata, message):
        if message.topic != HEARTBEAT_TOPIC or message.retain:
            return
        try:
            self._on_priority(heartbeat_priority(self._unwrap(message.payload)))
        except Exception as exc:   # 坏帧或 restore 的 RPC 失败：限频记日志
            self._errors += 1
            now = time.monotonic()
            if now - self._logged_at >= self.LOG_INTERVAL_S:
                print(f"[face_play] heartbeat handling failed ({self._errors} so far): {exc}",
                      flush=True)
                self._logged_at = now
