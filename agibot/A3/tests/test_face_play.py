"""face_play.py 的离线单测：固件绕行（SkillPilotFaceScreen）与屏幕仲裁（FaceArbiter）。

屏幕用假 rpc 测，看它发出的 PlayEmoticon / StopEmoticon 序列；仲裁用内存屏幕 + 假
clock 测，看 show / clear 序列。不依赖 ROS 2。
"""

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path

DEVICE_DIR = Path(__file__).resolve().parent.parent
if str(DEVICE_DIR) not in sys.path:
    sys.path.insert(0, str(DEVICE_DIR))

from face_play import (FACTORY_IDLE_PRIORITY, FaceArbiter, FaceWatchdog,  # noqa: E402
                       SkillPilotFaceScreen, heartbeat_priority, protobuf_fields, repeat_arg)


class Rejected(Exception):
    pass


class FakeRpc:
    def __init__(self):
        self.calls = []
        self.reject = set()

    def play_emoticon(self, e_path, repeat, priority):
        if "play" in self.reject:
            raise Rejected("play")
        self.calls.append(("play", e_path, repeat, priority))
        return {"state": "ok"}

    def stop_emoticon(self, priority):
        if "stop" in self.reject:
            raise Rejected("stop")
        self.calls.append(("stop", priority))
        return {"state": "ok"}


class MemoryScreen:
    """内存屏幕：记录调用；``delay`` 用来让两个调用有机会重叠。"""

    def __init__(self, idle_hold=False, delay=0.0):
        self.calls, self.loop, self.idle_hold = [], None, idle_hold
        self.reject = False
        self.delay = delay
        self._busy = threading.Lock()
        self.overlapped = False

    def _call(self, entry):
        if not self._busy.acquire(blocking=False):
            self.overlapped = True
            self._busy.acquire()
        try:
            time.sleep(self.delay)
            if self.reject:
                raise Rejected(entry[0])
            self.calls.append(entry)
            return {"robot_state": None}
        finally:
            self._busy.release()

    def show(self, e_path, repeat):
        result = self._call(("show", e_path, repeat))
        self.loop = e_path if repeat == 0 else None
        return result

    def clear(self):
        result = self._call(("clear",))
        self.loop = "/idle" if self.idle_hold else None
        return result

    def reassert(self):
        path = self.loop or ("/idle" if self.idle_hold else None)
        if path is None:
            return None
        result = self._call(("reassert", path))
        self.loop = path
        return result


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


EFFECTS = {
    "on_kws_wakeup": {"e_path": "/wake", "repeat": 1},
    "on_hearing": {"e_path": "/hear", "repeat": 1},
    "on_thinking": {"e_path": "/think", "repeat": 0},
    "on_speaking": {"e_path": "/speak", "repeat": 0},
    "on_error": {"e_path": "/error", "repeat": 1},
}


class ScreenTests(unittest.TestCase):
    def test_show_maps_loop_and_priority(self):
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc)
        screen.show("/a", 0)
        self.assertEqual(screen.loop, "/a")
        screen.show("/b", 2)
        self.assertIsNone(screen.loop)
        self.assertEqual(rpc.calls, [("play", "/a", -1, 440), ("play", "/b", 2, 440)])

    def test_clear_resends_the_loop_once_then_stops(self):
        # 量产固件 Stop 停不掉循环：先重发同一文件一遍，再 Stop；顺序不能反。
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc)
        screen.show("/think", 0)
        screen.clear()
        self.assertEqual(rpc.calls[1:], [("play", "/think", 1, 440), ("stop", 440)])

    def test_clear_switches_to_the_idle_clip(self):
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc, idle_e_path="/idle")
        screen.show("/think", 0)
        screen.clear()
        self.assertEqual(rpc.calls[1:], [("play", "/idle", 1, 440), ("stop", 440)])

    def test_clear_after_a_single_play_only_stops(self):
        # 单次表情自己会播完；重发会多播一遍。
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc, idle_e_path="/idle")
        screen.show("/wake", 1)
        screen.clear()
        self.assertEqual(rpc.calls[1:], [("stop", 440)])

    def test_rejected_stop_retries_only_the_stop(self):
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc)
        screen.show("/think", 0)
        rpc.reject.add("stop")
        with self.assertRaises(Rejected):
            screen.clear()
        rpc.reject.clear()
        screen.clear()
        self.assertEqual(rpc.calls[1:], [("play", "/think", 1, 440), ("stop", 440)])

    def test_idle_hold_loops_the_idle_face_once(self):
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc, idle_e_path="/neutral", idle_hold=True)
        screen.show("/think", 0)
        screen.clear()
        screen.clear()   # 已经停在中性脸上：不再发，免得重启动画
        self.assertEqual(rpc.calls[1:], [("play", "/neutral", -1, 440)])

    def test_reassert_replays_the_loop_or_the_idle_face(self):
        rpc = FakeRpc()
        screen = SkillPilotFaceScreen(rpc, "/idle", idle_hold=True)
        self.assertEqual(screen.reassert()["robot_state"], "ok")   # 还没播过：空闲脸
        screen.show("/think", 0)
        screen.reassert()
        self.assertEqual([c[1] for c in rpc.calls], ["/idle", "/think", "/think"])
        self.assertIsNone(SkillPilotFaceScreen(FakeRpc()).reassert())   # 没开 idle_hold：不动

    def test_idle_hold_needs_a_path(self):
        self.assertFalse(SkillPilotFaceScreen(FakeRpc(), idle_hold=True).idle_hold)


class TransitionTests(unittest.TestCase):
    """切换动画：当前脸按相位的过渡段 → 目标（一次换脸只换两个文件）。"""

    LOOPS = {"/think": 4.8, "/speak": 6.0, "/idle": 8.0}

    def table(self, current, target):
        if current not in self.LOOPS or target not in self.LOOPS:
            return None
        n = int(round(self.LOOPS[current] / 0.6))
        name = f"{current[1:]}_to_{target[1:]}"
        return {"loop_sec": self.LOOPS[current], "bridges": [(f"/{name}_{k:02d}", 0.3) for k in range(n)]}

    def setUp(self):
        self.rpc, self.clock, self.timers = FakeRpc(), Clock(), []
        self.screen = SkillPilotFaceScreen(self.rpc, "/idle", idle_hold=True, transitions=self.table,
                                           clock=self.clock,
                                           schedule=lambda d, cb: self.timers.append((d, cb)))

    def run_timers(self):
        timers, self.timers = self.timers, []
        for _, cb in sorted(timers, key=lambda x: x[0]):
            cb()

    def played(self):
        return [(c[1], c[2]) for c in self.rpc.calls if c[0] == "play"]

    def test_first_face_is_shown_directly(self):
        out = self.screen.show("/think", 0)
        self.assertEqual(out["lead_s"], 0.0)
        self.assertEqual(self.played(), [("/think", -1)])
        self.assertEqual(self.timers, [])

    def test_bridge_matches_the_loop_phase(self):
        self.screen.show("/think", 0)
        self.clock.now += 2.5                       # 循环播到 2.5 s：最近的是 2.4 s 那段（第 4 段）
        out = self.screen.show("/speak", 0)
        self.assertEqual(out["lead_s"], 0.3)
        self.assertEqual(self.played()[-1], ("/think_to_speak_04", 1))
        self.assertEqual(self.timers[0][0], 0.3)
        self.run_timers()
        self.assertEqual(self.played()[-1], ("/speak", -1))

    def test_return_to_idle_goes_through_a_bridge(self):
        self.screen.show("/speak", 0)
        self.clock.now += 6.0 * 3 + 0.1             # 第 4 遍刚开始：相位 0.1 → 第 0 段
        self.screen.clear()
        self.run_timers()
        self.assertEqual(self.played()[-2:], [("/speak_to_idle_00", 1), ("/idle", -1)])
        self.assertIsNone(self.screen.clear()["robot_state"])   # 已在空闲脸：不重发

    def test_newer_switch_voids_the_pending_target(self):
        self.screen.show("/think", 0)
        self.screen.show("/speak", 0)
        pending = self.timers.pop()
        self.screen.show("/idle", 0)                # 过渡段还没播完就又换脸
        pending[1]()                                # 旧的「接上说话循环」作废
        self.assertNotIn(("/speak", -1), self.played())
        self.assertEqual(self.played()[-1], ("/speak_to_idle_00", 1))   # 过渡里按第 0 帧算

    def test_finished_single_play_is_cut_directly(self):
        self.screen.show("/think", 1)
        self.clock.now += 5.0                       # 单次已播完（4.8 s）
        self.screen.show("/speak", 0)
        self.assertEqual(self.played()[-1], ("/speak", -1))

    def test_no_bridge_means_hard_cut(self):
        self.screen.show("/think", 0)
        self.screen.show("/other", 0)
        self.assertEqual(self.played()[-1], ("/other", -1))

    def test_rejected_bridge_changes_nothing(self):
        self.screen.show("/think", 0)
        self.rpc.reject.add("play")
        with self.assertRaises(Rejected):
            self.screen.show("/speak", 0)
        self.assertEqual(self.screen.loop, "/think")
        self.assertEqual(self.timers, [])

    def test_reassert_skips_transitions(self):
        self.screen.show("/think", 0)
        self.screen.reassert()
        self.assertEqual(self.played()[-1], ("/think", -1))

    def test_arbiter_adds_the_lead_to_single_play_timers(self):
        timers = []
        self.screen.show("/idle", 0)
        arbiter = FaceArbiter(self.screen, {"on_hearing": {"e_path": "/think", "repeat": 1}},
                              clock=self.clock, schedule=lambda d, cb: timers.append(d),
                              duration_of={"/think": 4.8}.get)
        arbiter.on_hook("on_hearing")
        self.assertAlmostEqual(timers[0], 0.3 + 4.8 - FaceArbiter.HANDBACK_EARLY_SEC)


class ArbiterTests(unittest.TestCase):
    def setUp(self):
        self.screen, self.clock = MemoryScreen(), Clock()
        self.standing = True
        self.timers = []
        self.arbiter = FaceArbiter(self.screen, EFFECTS, standing=lambda: self.standing,
                                   clock=self.clock,
                                   schedule=lambda delay, callback: self.timers.append((delay, callback)))

    def hook(self, name, advance=1.0):
        self.clock.now += advance
        return self.arbiter.on_hook(name)["state"]

    def test_unbound_hooks_touch_nothing(self):
        arbiter = FaceArbiter(self.screen, {}, standing=lambda: self.fail("queried standing"))
        for hook in FaceArbiter.HOOKS:
            self.assertEqual(arbiter.on_hook(hook)["state"], "skipped")
        self.assertEqual(self.screen.calls, [])

    def test_thinking_then_turn_end(self):
        self.assertEqual(self.hook("on_thinking"), "playing")
        self.assertEqual(self.hook("on_idle"), "stopped")
        self.assertEqual(self.screen.calls, [("show", "/think", 0), ("clear",)])
        self.assertEqual(self.hook("on_idle"), "skipped")   # 没占屏就不交回

    def test_not_standing_skips_state_hooks(self):
        self.standing = False
        self.assertEqual(self.hook("on_thinking"), "skipped")
        self.assertEqual(self.screen.calls, [])

    def test_throttle(self):
        self.assertEqual(self.hook("on_kws_wakeup"), "playing")
        self.assertEqual(self.hook("on_kws_wakeup", advance=0.1), "skipped")
        self.assertEqual(self.hook("on_kws_wakeup", advance=0.5), "playing")

    def test_hearing_does_not_interrupt_thinking_or_speaking(self):
        for busy in ("on_thinking", "on_speaking"):
            self.hook(busy)
            self.assertEqual(self.hook("on_hearing"), "skipped")
        self.hook("on_idle")
        self.assertEqual(self.hook("on_hearing"), "skipped")   # 说话表情还在：回合结束不交回

    def test_manual_play_wins_until_its_window_ends(self):
        self.arbiter.manual_play("/smile", 2)
        self.assertEqual(self.hook("on_thinking"), "skipped")
        self.assertEqual(self.hook("on_idle"), "skipped")
        self.clock.now += FaceArbiter.MANUAL_HOLD_SEC * 2
        self.assertEqual(self.hook("on_thinking"), "playing")

    def test_error_interrupts_manual_and_holds(self):
        self.arbiter.manual_play("/smile", 1)
        self.assertEqual(self.hook("on_error"), "playing")
        self.assertEqual(self.hook("on_idle", advance=1.0), "skipped")
        self.assertEqual(self.hook("on_idle", advance=FaceArbiter.ERROR_HOLD_SEC), "stopped")

    def test_error_loops_and_releases_on_its_own_timer(self):
        # 报错那一轮的 on_idle 被挡掉，之后不会再有事件：必须由定时器收尾，
        # 否则单次表情播完，屏幕自己回原厂（idle_hold 的中性脸出不来）。
        self.assertEqual(self.hook("on_error"), "playing")
        self.assertEqual(self.screen.calls, [("show", "/error", 0)])
        self.assertEqual(len(self.timers), 1)
        delay, release = self.timers[0]
        self.assertEqual(delay, FaceArbiter.ERROR_HOLD_SEC)
        self.clock.now += FaceArbiter.ERROR_HOLD_SEC
        self.assertEqual(release()["state"], "stopped")
        self.assertEqual(self.screen.calls[-1], ("clear",))
        self.assertIsNone(self.arbiter.showing)

    def test_error_timer_voided_by_a_newer_face(self):
        self.hook("on_error")
        first = self.timers[0][1]
        self.assertEqual(self.hook("on_thinking", advance=1.0), "playing")
        self.assertEqual(first()["state"], "skipped")   # 屏幕上已不是这次报错
        self.assertEqual(self.arbiter.showing, "on_thinking")
        self.assertNotIn(("clear",), self.screen.calls)

    def test_new_error_voids_the_old_timer(self):
        self.hook("on_error")
        old = self.timers[0][1]
        self.assertEqual(self.hook("on_error", advance=1.0), "playing")
        new = self.timers[1][1]
        self.assertEqual(old()["state"], "skipped")
        self.assertEqual(new()["state"], "stopped")
        self.assertIsNone(self.arbiter.showing)

    def test_speaking_survives_turn_end_until_speech_ends(self):
        self.hook("on_speaking")
        seq = self.arbiter.speech_seq
        self.assertEqual(self.hook("on_idle"), "skipped")
        self.assertEqual(self.arbiter.release_after_speech(seq)["state"], "stopped")
        self.assertEqual(self.screen.calls, [("show", "/speak", 0), ("clear",)])

    def test_next_sentence_voids_the_pending_release(self):
        # 一段话分几句播：上一句的「说完」在下一句开口之后才到期，不能把脸收掉。
        self.hook("on_speaking")
        seq = self.arbiter.speech_seq
        self.assertEqual(self.hook("on_speaking"), "skipped")   # 已在说话表情上：不重启动画
        self.assertEqual(self.arbiter.release_after_speech(seq)["state"], "skipped")
        self.assertEqual(self.screen.calls, [("show", "/speak", 0)])

    def test_release_after_speech_ignores_other_faces(self):
        self.hook("on_thinking")
        self.assertEqual(self.arbiter.release_after_speech(self.arbiter.speech_seq)["state"], "skipped")

    def test_idle_hold_turn_end_always_releases(self):
        self.screen.idle_hold = True
        self.assertEqual(self.hook("on_idle"), "stopped")

    def test_rejected_screen_call_keeps_state(self):
        self.screen.reject = True
        with self.assertRaises(Rejected):
            self.hook("on_thinking")
        self.assertIsNone(self.arbiter.showing)
        self.screen.reject = False
        self.assertEqual(self.hook("on_thinking", advance=0.0), "playing")   # 没记节流

    def test_concurrent_error_and_idle_show_the_error(self):
        # agent-core 报错那一轮并发、无序地发出 on_error 和 on_idle。
        screen = MemoryScreen(delay=0.05)
        arbiter = FaceArbiter(screen, EFFECTS)
        arbiter.on_hook("on_thinking")
        threads = [threading.Thread(target=arbiter.on_hook, args=(h,)) for h in ("on_error", "on_idle")]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertFalse(screen.overlapped)
        self.assertEqual(screen.calls[-1], ("show", "/error", 0))
        self.assertEqual(arbiter.showing, "on_error")

    def test_slow_standing_check_cannot_land_after_turn_end(self):
        # 站立检查在锁内：卡在它上面的 on_thinking 不会晚于后到的 on_idle 生效。
        gate = threading.Event()
        arbiter = FaceArbiter(self.screen, EFFECTS, standing=lambda: gate.wait(1) or True)
        thinking = threading.Thread(target=arbiter.on_hook, args=("on_thinking",))
        thinking.start()
        time.sleep(0.05)
        idle = threading.Thread(target=arbiter.on_hook, args=("on_idle",))
        idle.start()
        gate.set()
        thinking.join()
        idle.join()
        self.assertEqual(self.screen.calls, [("show", "/think", 0), ("clear",)])


class ConfigTests(unittest.TestCase):
    def test_repeat_arg(self):
        self.assertEqual([repeat_arg(v) for v in (0, 3, 2.0, "4")], [0, 3, 2, 4])
        for bad in (-1, -0.5, 0.5, True, None, "x"):
            with self.assertRaises(ValueError, msg=repr(bad)):
                repeat_arg(bad)

    def test_empty_paths_are_unbound(self):
        self.assertEqual(FaceArbiter.parse_effects({"on_thinking": {"e_path": "", "repeat": 0}}), {})

    def test_bad_effects(self):
        for bad in ("x", {"on_dancing": {"e_path": "/x"}}, {"on_idle": {"e_path": "/x"}},
                    {"on_thinking": "/x"}, {"on_thinking": {"e_path": 3}},
                    {"on_thinking": {"e_path": "/x", "repeat": -1}}):
            with self.assertRaises(ValueError, msg=repr(bad)):
                FaceArbiter.parse_effects(bad)


class ErrorSpeechTests(unittest.TestCase):
    """tts speak 带 error：先报错表情，保持窗口到期后换说话表情或交回。"""

    def setUp(self):
        self.screen, self.clock, self.timers = MemoryScreen(), Clock(), []
        self.arbiter = FaceArbiter(self.screen, EFFECTS, clock=self.clock,
                                   schedule=lambda d, cb: self.timers.append((d, cb)))

    def test_error_speech_shows_error_then_speaking(self):
        self.assertEqual(self.arbiter.on_hook("on_speaking", error=True)["hook"], "on_error")
        self.assertEqual(self.screen.calls, [("show", "/error", 0)])
        delay, expire = self.timers[0]
        self.assertEqual(delay, FaceArbiter.ERROR_HOLD_SEC)
        self.clock.now += delay
        self.assertEqual(expire()["hook"], "on_speaking")   # 还在说：换说话表情
        self.assertEqual(self.screen.calls[-1], ("show", "/speak", 0))
        seq = self.arbiter.speech_seq
        self.assertEqual(self.arbiter.release_after_speech(seq)["state"], "stopped")
        self.assertIsNone(self.arbiter.showing)

    def test_short_error_sentence_keeps_the_error_for_the_full_hold(self):
        self.arbiter.on_hook("on_speaking", error=True)
        seq = self.arbiter.speech_seq
        self.assertEqual(self.arbiter.release_after_speech(seq)["state"], "skipped")
        self.assertEqual(self.arbiter.showing, "on_error")   # 说完了，报错脸还要撑满 3 s
        self.clock.now += FaceArbiter.ERROR_HOLD_SEC
        self.assertEqual(self.timers[0][1]()["state"], "stopped")
        self.assertEqual(self.screen.calls, [("show", "/error", 0), ("clear",)])

    def test_turn_end_during_error_speech_is_held(self):
        self.arbiter.on_hook("on_speaking", error=True)
        self.clock.now += 1.0
        self.assertEqual(self.arbiter.on_hook("on_idle")["state"], "skipped")

    def test_error_flag_without_an_error_face_falls_back_to_speaking(self):
        effects = {k: v for k, v in EFFECTS.items() if k != "on_error"}
        arbiter = FaceArbiter(self.screen, effects)
        self.assertEqual(arbiter.on_hook("on_speaking", error=True)["hook"], "on_speaking")
        self.assertEqual(self.screen.calls, [("show", "/speak", 0)])

    def test_plain_speaking_is_unchanged(self):
        self.assertEqual(self.arbiter.on_hook("on_speaking")["hook"], "on_speaking")
        self.assertEqual(self.timers, [])


class ErrorSpeechHearingTests(unittest.TestCase):
    """A3 真机（12-16）：报错的话说到一半，VAD 听到机器人自己的声音触发 on_hearing，
    1.6 s 就把报错脸换成了聆听脸；而 perception tts 说完只发不带参数的 on_idle，
    报错脸上的「说完」又收不到，到期后会换成说话脸一直不收。"""

    def setUp(self):
        self.screen, self.clock, self.timers = MemoryScreen(idle_hold=True), Clock(), []
        self.arbiter = FaceArbiter(self.screen, EFFECTS, clock=self.clock,
                                   schedule=lambda d, cb: self.timers.append((d, cb)))

    def test_hearing_does_not_replace_the_error_face(self):
        self.arbiter.on_hook("on_speaking", error=True)
        self.clock.now += 1.6
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "skipped")
        self.assertEqual(self.arbiter.showing, "on_error")

    def test_hearing_is_ignored_while_the_robot_speaks(self):
        self.arbiter.on_hook("on_speaking", error=True)
        self.clock.now += FaceArbiter.ERROR_HOLD_SEC
        self.timers[0][1]()                              # 报错到期，还在说 → 说话脸
        self.clock.now += 1.0
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "skipped")

    def test_speech_end_during_the_error_face_hands_back_at_expiry(self):
        self.arbiter.on_hook("on_speaking", error=True)
        self.assertTrue(self.arbiter.speaking)
        self.arbiter.release_after_speech(self.arbiter.speech_seq)   # 说完了，报错脸还在
        self.assertFalse(self.arbiter.speaking)
        self.assertEqual(self.arbiter.showing, "on_error")
        self.clock.now += FaceArbiter.ERROR_HOLD_SEC
        self.assertEqual(self.timers[0][1]()["state"], "stopped")   # 到期交回，不换说话脸
        self.assertIsNone(self.arbiter.showing)

    def test_hearing_works_again_after_speech(self):
        self.arbiter.on_hook("on_speaking")
        self.arbiter.release_after_speech(self.arbiter.speech_seq)
        self.clock.now += 1.0
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "playing")


class TimedReleaseTests(unittest.TestCase):
    """有限遍数的表情按表情库时长收尾，不留给固件回原厂。"""

    def setUp(self):
        self.screen, self.clock, self.timers = MemoryScreen(idle_hold=True), Clock(), []
        durations = {"/wake": 8.0, "/hear": 8.0, "/smile": 2.0}
        self.arbiter = FaceArbiter(self.screen, EFFECTS, clock=self.clock,
                                   schedule=lambda d, cb: self.timers.append((d, cb)),
                                   duration_of=durations.get)

    def test_single_play_hook_returns_to_idle_when_done(self):
        self.arbiter.on_hook("on_hearing")
        delay, expire = self.timers[0]
        self.assertEqual(delay, 8.0 - FaceArbiter.HANDBACK_EARLY_SEC)   # 提前一点换走，不露原厂画面
        self.assertEqual(expire()["state"], "stopped")
        self.assertEqual(self.screen.calls, [("show", "/hear", 1), ("clear",)])
        self.assertIsNone(self.arbiter.showing)

    def test_newer_face_voids_the_timer(self):
        self.arbiter.on_hook("on_hearing")
        self.clock.now += 1.0
        self.arbiter.on_hook("on_thinking")
        self.assertEqual(self.timers[0][1]()["state"], "skipped")
        self.assertEqual(self.arbiter.showing, "on_thinking")

    def test_loops_and_unknown_durations_get_no_timer(self):
        self.arbiter.on_hook("on_thinking")             # repeat 0
        arbiter = FaceArbiter(self.screen, EFFECTS, schedule=lambda d, cb: self.timers.append(d))
        arbiter.on_hook("on_kws_wakeup")                  # 时长未知
        self.assertEqual(self.timers, [])

    def test_manual_finite_play_returns_to_idle(self):
        self.arbiter.manual_play("/smile", 2, duration_s=4.0)
        delay, expire = self.timers[0]
        self.assertEqual(delay, 4.0 - FaceArbiter.HANDBACK_EARLY_SEC)
        self.assertEqual(expire()["state"], "stopped")
        self.assertIsNone(self.arbiter.showing)

    def test_running_single_play_is_not_resent(self):
        # 固件对同一文件再发 repeat=1 只会让它播完这一遍就停；定时器若按重发时刻往后推，
        # 中间就露出原厂画面（A3 实测：VAD 连续触发 on_hearing）。
        self.arbiter.on_hook("on_hearing")
        self.clock.now += 3.0
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "skipped")
        self.assertEqual(self.screen.calls, [("show", "/hear", 1)])
        self.assertEqual(len(self.timers), 1)                    # 只有第一次的定时器
        self.assertEqual(self.timers[0][1]()["state"], "stopped")

    def test_same_file_from_another_hook_is_not_resent(self):
        effects = {"on_kws_wakeup": {"e_path": "/wake", "repeat": 1},
                   "on_hearing": {"e_path": "/wake", "repeat": 1}}
        arbiter = FaceArbiter(self.screen, effects, clock=self.clock,
                              schedule=lambda d, cb: self.timers.append((d, cb)),
                              duration_of={"/wake": 8.0}.get)
        arbiter.on_hook("on_kws_wakeup")
        self.clock.now += 1.0
        self.assertEqual(arbiter.on_hook("on_hearing")["state"], "skipped")

    def test_single_play_can_replay_after_it_ends(self):
        self.arbiter.on_hook("on_hearing")
        self.timers[0][1]()                                       # 播完交回
        self.clock.now += 9.0
        self.assertEqual(self.arbiter.on_hook("on_hearing")["state"], "playing")

    def test_manual_loop_gets_no_timer(self):
        self.arbiter.manual_play("/smile", 0, duration_s=None)
        self.assertEqual(self.timers, [])


class IdleHoldTests(unittest.TestCase):
    """idle_hold：启动就播空闲脸；看门狗把掉回原厂画面的屏幕拉回来。"""

    def setUp(self):
        self.screen, self.clock = MemoryScreen(idle_hold=True), Clock()
        self.arbiter = FaceArbiter(self.screen, EFFECTS, clock=self.clock,
                                   schedule=lambda d, cb: None)
        self.watchdog = FaceWatchdog(self.arbiter, clock=self.clock)

    def beat(self, priority, advance=0.1):
        self.clock.now += advance
        return self.watchdog.on_priority(priority)

    def test_start_idle_shows_the_idle_face(self):
        self.assertEqual(self.arbiter.start_idle()["state"], "idle_shown")
        self.assertEqual(self.screen.calls, [("reassert", "/idle")])

    def test_start_idle_without_idle_hold_does_nothing(self):
        arbiter = FaceArbiter(MemoryScreen(), EFFECTS)
        self.assertEqual(arbiter.start_idle()["state"], "skipped")

    def test_start_idle_leaves_a_face_already_shown(self):
        self.arbiter.on_hook("on_thinking")
        self.assertEqual(self.arbiter.start_idle()["state"], "skipped")

    def test_factory_screen_is_pulled_back_after_debounce(self):
        self.arbiter.start_idle()
        self.assertIsNone(self.beat(FACTORY_IDLE_PRIORITY))
        self.assertIsNone(self.beat(FACTORY_IDLE_PRIORITY))          # 0.1 s：还在防抖
        self.assertIsNone(self.beat(FACTORY_IDLE_PRIORITY, 0.1))     # 0.2 s
        self.assertEqual(self.beat(FACTORY_IDLE_PRIORITY, 0.15)["state"], "restored")
        self.assertEqual(self.screen.calls[-1], ("reassert", "/idle"))
        self.assertEqual(self.watchdog.restores, 1)

    def test_brief_factory_frame_is_ignored(self):
        self.beat(FACTORY_IDLE_PRIORITY)
        self.beat(440)                                   # 切换瞬间：马上又是本卡的表情
        self.assertIsNone(self.beat(FACTORY_IDLE_PRIORITY, 0.5))
        self.assertEqual(self.screen.calls, [])

    def test_other_priorities_are_left_alone(self):
        for _ in range(20):
            self.assertIsNone(self.beat(200))            # 原厂更高优先级的提示：不碰
        self.assertEqual(self.screen.calls, [])

    def test_cooldown_between_restores(self):
        for _ in range(5):                               # 0.4 s：过了防抖，补一次
            self.beat(FACTORY_IDLE_PRIORITY)
        self.assertEqual(self.watchdog.restores, 1)
        calls = len(self.screen.calls)
        for _ in range(10):                              # 1 s 内又掉回去：冷却中不补
            self.beat(FACTORY_IDLE_PRIORITY)
        self.assertEqual(len(self.screen.calls), calls)
        for _ in range(12):
            self.beat(FACTORY_IDLE_PRIORITY)
        self.assertGreater(len(self.screen.calls), calls)

    def test_restore_replays_a_looping_state_face(self):
        self.arbiter.on_hook("on_thinking")
        self.assertEqual(self.arbiter.restore()["state"], "restored")
        self.assertEqual(self.screen.calls[-1], ("reassert", "/think"))
        self.assertEqual(self.arbiter.showing, "on_thinking")

    def test_restore_hands_back_a_cleared_single_play(self):
        self.arbiter.on_hook("on_hearing")               # repeat 1，被别人提前清掉了
        self.assertEqual(self.arbiter.restore()["state"], "stopped")
        self.assertIsNone(self.arbiter.showing)

    def test_restore_without_idle_hold_is_a_no_op(self):
        arbiter = FaceArbiter(MemoryScreen(), EFFECTS)
        self.assertEqual(arbiter.restore()["state"], "skipped")


class HeartbeatParseTests(unittest.TestCase):
    @staticmethod
    def varint(n):
        out = bytearray()
        while True:
            b = n & 0x7F
            n >>= 7
            out.append(b | (0x80 if n else 0))
            if not n:
                return bytes(out)

    def message(self, path, priority, status=2):
        p = path.encode()
        header = b"\x12\x07\x18\x9b\xe6\xd5\x98\xa6\x34"   # 嵌套消息，跳过即可
        return (b"\x0a" + self.varint(len(header)) + header
                + b"\x12" + self.varint(len(p)) + p
                + b"\x20" + self.varint(0) + b"\x30" + self.varint(priority)
                + b"\x38" + self.varint(status) + b"\x41" + b"\x00" * 8)

    def test_priority_and_path(self):
        msg = self.message("/agibot/data/resources/default/emoticon/current_style/disable_voice/emoticon.mp4",
                           1040)
        self.assertEqual(heartbeat_priority(msg), 1040)
        self.assertTrue(protobuf_fields(msg)[2].endswith(b"disable_voice/emoticon.mp4"))
        self.assertEqual(heartbeat_priority(self.message("/x", 440)), 440)

    def test_truncated_frame_raises(self):
        with self.assertRaises(ValueError):
            protobuf_fields(self.message("/x", 440)[:-12])

    def test_missing_priority_is_none(self):
        self.assertIsNone(heartbeat_priority(b"\x12\x02/x"))


if __name__ == "__main__":
    unittest.main()
