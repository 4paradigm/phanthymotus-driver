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

from face_play import FaceArbiter, SkillPilotFaceScreen, repeat_arg  # noqa: E402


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
        return self._call(("show", e_path, repeat))

    def clear(self):
        return self._call(("clear",))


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

    def test_idle_hold_needs_a_path(self):
        self.assertFalse(SkillPilotFaceScreen(FakeRpc(), idle_hold=True).idle_hold)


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


if __name__ == "__main__":
    unittest.main()
