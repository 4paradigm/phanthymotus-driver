"""face_play.py 的离线单测：屏幕仲裁（FaceArbiter）与 SkillPilot face screen adapter。

仲裁规则用内存 face screen + 假 clock 测，只看 screen 收到的 show / clear 序列和
info()；固件绕法（循环收尾）用假 rpc 测 SkillPilotFaceScreen。都不依赖 ROS 2。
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

from face_play import FaceArbiter, SkillPilotFaceScreen  # noqa: E402


class Rejected(Exception):
    """机器人拒绝（相当于 device.RpcError）。"""


class MemoryFaceScreen:
    """face screen 的内存 adapter：记录调用，可设为拒绝或变慢。"""

    def __init__(self, delay: float = 0.0):
        self.calls = []
        self.reject_show = False
        self.reject_clear = False
        self.delay = delay
        self._busy = threading.Lock()
        self.overlapped = False  # 两个调用同时进行过

    def _enter(self):
        if not self._busy.acquire(blocking=False):
            self.overlapped = True
            self._busy.acquire()
        if self.delay:
            time.sleep(self.delay)

    def show(self, e_path, e_id, repeat):
        self._enter()
        try:
            if self.reject_show:
                raise Rejected("show")
            self.calls.append(("show", e_path, e_id, repeat))
            return {"robot_state": None}
        finally:
            self._busy.release()

    def clear(self):
        self._enter()
        try:
            if self.reject_clear:
                raise Rejected("clear")
            self.calls.append(("clear",))
            return {"robot_state": None}
        finally:
            self._busy.release()


class FakeClock:
    def __init__(self, start: float = 1000.0):
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float):
        self.now += seconds


EFFECTS = {
    "on_kws_wakeup": {"e_path": "/emo/wake", "repeat": 1},
    "on_thinking": {"e_path": "/emo/think", "repeat": 0},
    "on_error": {"e_path": "/emo/error", "repeat": 1},
    "on_idle": {"cancel": True},
}

FULL_EFFECTS = {**EFFECTS,
                "on_hearing": {"e_path": "/emo/listen", "repeat": 1},
                "on_speaking": {"e_path": "/emo/speak", "repeat": 0}}

SHOW_WAKE = ("show", "/emo/wake", None, 1)
SHOW_LISTEN = ("show", "/emo/listen", None, 1)
SHOW_SPEAK = ("show", "/emo/speak", None, 0)
SHOW_THINK = ("show", "/emo/think", None, 0)
SHOW_ERROR = ("show", "/emo/error", None, 1)
CLEAR = ("clear",)


class ArbiterCase(unittest.TestCase):
    def make(self, effects=EFFECTS, standing=True, **kwargs):
        self.screen = MemoryFaceScreen()
        self.clock = FakeClock()
        self.standing_calls = 0
        self.is_standing = standing

        def standing_fn():
            self.standing_calls += 1
            return self.is_standing

        return FaceArbiter(self.screen, effects, standing=standing_fn, clock=self.clock, **kwargs)


class ConfigTests(ArbiterCase):
    def test_rejects_unknown_hook(self):
        with self.assertRaises(ValueError):
            self.make(effects={"on_dancing": {"e_path": "/x"}})

    def test_rejects_non_mapping(self):
        with self.assertRaises(ValueError):
            self.make(effects=["on_thinking"])
        with self.assertRaises(ValueError):
            self.make(effects={"on_thinking": "/x"})

    def test_rejects_bad_repeat(self):
        for bad in (-1, True, "0", 1.5):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.make(effects={"on_error": {"e_path": "/x", "repeat": bad}})

    def test_rejects_non_string_path(self):
        for bad in (123, ["/x"], {"path": "/x"}):
            with self.assertRaises(ValueError, msg=repr(bad)):
                self.make(effects={"on_thinking": {"e_path": bad, "repeat": 0}})

    def test_rejects_idle_path(self):
        with self.assertRaises(ValueError):
            self.make(effects={"on_idle": {"e_path": "/x"}})

    def test_from_config_reads_hold_settings(self):
        arbiter = FaceArbiter.from_config(MemoryFaceScreen(), {
            "effects": EFFECTS, "manual_hold_sec": 4, "error_hold_sec": 0})
        info = arbiter.info()
        self.assertEqual((info["manual_hold_sec"], info["error_hold_sec"]), (4.0, 0.0))

    def test_from_config_defaults(self):
        info = FaceArbiter.from_config(MemoryFaceScreen(), {"enabled": True}).info()
        self.assertEqual((info["manual_hold_sec"], info["error_hold_sec"]), (10.0, 3.0))

    def test_from_config_reads_idle_hold(self):
        self.assertFalse(FaceArbiter.from_config(MemoryFaceScreen(), {"enabled": True}).idle_hold)
        self.assertTrue(FaceArbiter.from_config(
            MemoryFaceScreen(), {"idle_hold": True, "idle_e_path": "/emo/neutral"}).idle_hold)
        # 没有 idle_e_path 时没有可停的画面，按关处理。
        self.assertFalse(FaceArbiter.from_config(
            MemoryFaceScreen(), {"idle_hold": True}).idle_hold)


class StateHookTests(ArbiterCase):
    def test_bound_hooks_show_configured_effects(self):
        arbiter = self.make()
        self.assertEqual(arbiter.on_hook("on_kws_wakeup")["state"], "playing")
        arbiter.on_hook("on_thinking")
        self.assertEqual(self.screen.calls, [SHOW_WAKE, SHOW_THINK])
        self.assertEqual(arbiter.info()["skipped"], 0)

    def test_unknown_hook_raises(self):
        with self.assertRaises(ValueError):
            self.make().on_hook("on_dancing")

    def test_placeholder_path_is_unbound(self):
        arbiter = self.make(effects={"on_kws_wakeup": {"e_path": "", "repeat": 1}})
        self.assertEqual(arbiter.on_hook("on_kws_wakeup"), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [])
        self.assertEqual(arbiter.info()["skipped"], 1)

    def test_unbound_hooks_do_not_check_standing(self):
        # 默认配置下每轮对话都会触发钩子；未绑定时不能多出站立检查的 RPC。
        arbiter = self.make(effects=None)
        for hook_id in FaceArbiter.HOOKS:
            arbiter.on_hook(hook_id)
        self.assertEqual(self.standing_calls, 0)
        self.assertEqual(self.screen.calls, [])
        self.assertEqual(arbiter.info()["skipped"], len(FaceArbiter.HOOKS))

    def test_not_standing_skips_state_hooks(self):
        arbiter = self.make(standing=False)
        for hook_id in FaceArbiter.STATE_HOOKS:
            self.assertEqual(arbiter.on_hook(hook_id), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [])
        self.assertEqual(arbiter.info()["skipped"], len(FaceArbiter.STATE_HOOKS))
        self.assertFalse(arbiter.info()["manual"])

    def test_same_hook_throttled_within_half_second(self):
        arbiter = self.make()
        arbiter.on_hook("on_thinking")
        self.clock.advance(0.4)
        self.assertEqual(arbiter.on_hook("on_thinking"), {"state": "skipped"})
        self.clock.advance(0.2)
        arbiter.on_hook("on_thinking")
        self.assertEqual(self.screen.calls, [SHOW_THINK, SHOW_THINK])

    def test_throttle_is_per_hook(self):
        arbiter = self.make()
        arbiter.on_hook("on_thinking")
        arbiter.on_hook("on_error")
        self.assertEqual(self.screen.calls, [SHOW_THINK, SHOW_ERROR])


class TurnEndTests(ArbiterCase):
    def test_noop_when_screen_not_owned(self):
        arbiter = self.make(effects=None)
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [])
        self.assertEqual(arbiter.info()["skipped"], 1)

    def test_clears_after_state_effect(self):
        arbiter = self.make()
        arbiter.on_hook("on_kws_wakeup")
        self.assertTrue(arbiter.info()["screen_owned"])
        out = arbiter.on_hook("on_idle")
        self.assertTrue(out["is_stop"])
        self.assertEqual(self.screen.calls, [SHOW_WAKE, CLEAR])
        self.assertFalse(arbiter.info()["screen_owned"])
        # 交回之后的下一次回合结束不再碰屏幕。
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_WAKE, CLEAR])

    def test_not_gated_by_standing(self):
        arbiter = self.make()
        arbiter.on_hook("on_thinking")
        self.is_standing = False
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_THINK, CLEAR])

    def test_error_face_survives_same_turn_end(self):
        arbiter = self.make()
        arbiter.on_hook("on_thinking")
        arbiter.on_hook("on_error")
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.clock.advance(2.9)
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.clock.advance(0.2)
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_THINK, SHOW_ERROR, CLEAR])

    def test_turn_end_before_error_still_shows_error(self):
        # agent-core 并发发出 on_error 与 on_idle，on_idle 可能先到。
        arbiter = self.make()
        arbiter.on_hook("on_thinking")
        arbiter.on_hook("on_idle")
        arbiter.on_hook("on_error")
        self.assertEqual(self.screen.calls, [SHOW_THINK, CLEAR, SHOW_ERROR])
        self.assertTrue(arbiter.info()["screen_owned"])

    def test_zero_error_hold_clears_immediately(self):
        arbiter = self.make(error_hold_sec=0)
        arbiter.on_hook("on_error")
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_ERROR, CLEAR])

    def test_idle_hold_settles_free_screen(self):
        # idle_hold：屏幕没被本卡占用时，回合结束也把空闲画面拉回 idle_e_path。
        # 真实 adapter 在已经停住时不发 RPC，这里用内存 adapter 只看 clear 调用。
        arbiter = self.make(idle_hold=True)
        out = arbiter.on_hook("on_idle")
        self.assertEqual(out["state"], "stopped")
        self.assertEqual(self.screen.calls, [CLEAR])
        self.assertEqual(arbiter.info()["skipped"], 0)

    def test_idle_hold_still_respects_error_hold(self):
        arbiter = self.make(idle_hold=True)
        arbiter.on_hook("on_error")
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.clock.advance(3.1)
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_ERROR, CLEAR])


class ManualPlayTests(ArbiterCase):
    def test_manual_play_preempts_state_hooks(self):
        arbiter = self.make()
        out = arbiter.manual_play("/emo/manual", None, 1)
        self.assertEqual(out["mode"], "manual")
        arbiter.on_hook("on_thinking")
        arbiter.on_hook("on_kws_wakeup")
        self.assertEqual(self.screen.calls, [("show", "/emo/manual", None, 1)])
        self.assertTrue(arbiter.info()["manual"])
        self.assertEqual(arbiter.info()["skipped"], 2)

    def test_error_interrupts_manual_mode(self):
        arbiter = self.make()
        arbiter.manual_play("/emo/manual", None, 1)
        arbiter.on_hook("on_error")
        self.assertFalse(arbiter.info()["manual"])
        self.clock.advance(0.6)
        arbiter.on_hook("on_thinking")
        self.assertEqual(self.screen.calls[1:], [SHOW_ERROR, SHOW_THINK])

    def test_manual_window_expires(self):
        arbiter = self.make(manual_hold_sec=10)
        arbiter.manual_play("/emo/manual", None, 1)
        self.clock.advance(9.9)
        self.assertEqual(arbiter.on_hook("on_thinking"), {"state": "skipped"})
        self.clock.advance(0.2)
        self.assertFalse(arbiter.info()["manual"])
        arbiter.on_hook("on_thinking")
        self.assertEqual(self.screen.calls[-1], SHOW_THINK)

    def test_manual_window_scales_with_repeat(self):
        arbiter = self.make(manual_hold_sec=10)
        arbiter.manual_play("/emo/manual", None, 3)
        self.clock.advance(29)
        self.assertTrue(arbiter.info()["manual"])
        self.clock.advance(2)
        self.assertFalse(arbiter.info()["manual"])

    def test_manual_loop_holds_one_window(self):
        arbiter = self.make(manual_hold_sec=10)
        arbiter.manual_play("/emo/manual", None, 0)
        self.clock.advance(9)
        self.assertTrue(arbiter.info()["manual"])
        self.clock.advance(2)
        self.assertFalse(arbiter.info()["manual"])

    def test_manual_forwards_e_id_and_repeat(self):
        arbiter = self.make()
        arbiter.manual_play("/emo/manual", 15, 2)
        self.assertEqual(self.screen.calls, [("show", "/emo/manual", 15, 2)])

    def test_bad_repeat_types_rejected_before_screen(self):
        # PR #716 评审：int() 会把 -0.5 截成 0（变成循环）、把 True 当成 1。
        arbiter = self.make()
        for bad in (-0.5, 0.5, True, False, "-1", "1.5", "abc", None, [1]):
            with self.assertRaises(ValueError, msg=repr(bad)):
                arbiter.manual_play("/emo/manual", None, bad)
        with self.assertRaises(ValueError):
            arbiter.manual_play("/emo/manual", -3, 1)
        with self.assertRaises(ValueError):
            arbiter.manual_play("/emo/manual", True, 1)
        self.assertEqual(self.screen.calls, [])

    def test_integer_like_repeat_accepted(self):
        # JSON 整数、整数值浮点（1.0）、纯数字字符串（"2"）都按整数处理。
        arbiter = self.make()
        arbiter.manual_play("/emo/a", None, 1.0)
        arbiter.manual_play("/emo/b", "7", "2")
        arbiter.manual_play("/emo/c", None, 0)
        self.assertEqual(self.screen.calls, [("show", "/emo/a", None, 1), ("show", "/emo/b", 7, 2),
                                             ("show", "/emo/c", None, 0)])

    def test_negative_repeat_rejected_before_screen(self):
        arbiter = self.make()
        with self.assertRaises(ValueError):
            arbiter.manual_play("/emo/manual", None, -1)
        self.assertEqual(self.screen.calls, [])

    def test_cancel_exits_manual_mode(self):
        arbiter = self.make()
        arbiter.manual_play("/emo/manual", None, 1)
        out = arbiter.cancel()
        self.assertTrue(out["is_stop"])
        self.assertFalse(arbiter.info()["manual"])
        arbiter.on_hook("on_thinking")
        self.assertEqual(self.screen.calls[1:], [CLEAR, SHOW_THINK])

    def test_turn_end_keeps_manual_window(self):
        # skill 在同一轮调 play 后，agent-core 的回合结束 on_idle 不能立刻停掉。
        arbiter = self.make(manual_hold_sec=10)
        arbiter.manual_play("/emo/manual", None, 1)
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [("show", "/emo/manual", None, 1)])
        self.assertTrue(arbiter.info()["manual"])
        self.assertTrue(arbiter.info()["screen_owned"])

    def test_turn_end_releases_after_manual_window(self):
        arbiter = self.make(manual_hold_sec=10)
        arbiter.manual_play("/emo/manual", None, 2)
        self.clock.advance(20)
        self.assertTrue(arbiter.on_hook("on_idle")["is_stop"])
        self.assertEqual(self.screen.calls,
                         [("show", "/emo/manual", None, 2), CLEAR])
        self.assertFalse(arbiter.info()["screen_owned"])

    def test_cancel_always_clears(self):
        # 上游语义：cancel 总会发停止，不看屏幕是否被本卡占用。
        arbiter = self.make(effects=None)
        arbiter.cancel()
        self.assertEqual(self.screen.calls, [CLEAR])


class ScreenRejectionTests(ArbiterCase):
    def test_rejected_hook_keeps_screen_free_and_retryable(self):
        arbiter = self.make()
        self.screen.reject_show = True
        with self.assertRaises(Rejected):
            arbiter.on_hook("on_kws_wakeup")
        self.assertFalse(arbiter.info()["screen_owned"])
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        # 节流时间戳没记下：同一钩子立刻重试能播。
        self.screen.reject_show = False
        arbiter.on_hook("on_kws_wakeup")
        self.assertEqual(self.screen.calls, [SHOW_WAKE])

    def test_rejected_manual_play_stays_auto(self):
        arbiter = self.make()
        self.screen.reject_show = True
        with self.assertRaises(Rejected):
            arbiter.manual_play("/emo/manual", None, 1)
        self.assertFalse(arbiter.info()["manual"])
        self.assertFalse(arbiter.info()["screen_owned"])

    def test_rejected_clear_keeps_screen_owned_for_retry(self):
        arbiter = self.make()
        arbiter.on_hook("on_kws_wakeup")
        self.screen.reject_clear = True
        with self.assertRaises(Rejected):
            arbiter.on_hook("on_idle")
        self.assertTrue(arbiter.info()["screen_owned"])
        self.screen.reject_clear = False
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_WAKE, CLEAR])

    def test_rejected_error_keeps_manual_mode(self):
        arbiter = self.make()
        arbiter.manual_play("/emo/manual", None, 1)
        self.screen.reject_show = True
        with self.assertRaises(Rejected):
            arbiter.on_hook("on_error")
        # 报错表情没播出去：手动模式和屏幕占用都保持原样。
        self.assertTrue(arbiter.info()["manual"])
        self.assertTrue(arbiter.info()["screen_owned"])


class HearingAndSpeakingTests(ArbiterCase):
    def test_full_turn(self):
        # 开口 → 思考 → 说话 → 说话期间回合结束 → 说完交回原厂。
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.on_hook("on_hearing")
        arbiter.on_hook("on_thinking")
        arbiter.speaking_started()
        self.assertEqual(arbiter.on_hook("on_idle"), {"state": "skipped"})
        self.assertEqual(arbiter.info()["showing"], "on_speaking")
        out = arbiter.speaking_ended()
        self.assertTrue(out["is_stop"])
        self.assertEqual(self.screen.calls, [SHOW_LISTEN, SHOW_THINK, SHOW_SPEAK, CLEAR])
        self.assertFalse(arbiter.info()["screen_owned"])

    def test_hearing_ignored_while_thinking_or_speaking(self):
        # 机器人自己的声音、思考中的补充都会触发 VAD，不能把脸切成聆听。
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.on_hook("on_thinking")
        self.assertEqual(arbiter.on_hook("on_hearing"), {"state": "skipped"})
        arbiter.speaking_started()
        self.clock.advance(1)
        self.assertEqual(arbiter.on_hook("on_hearing"), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [SHOW_THINK, SHOW_SPEAK])

    def test_hearing_after_turn_end_plays_again(self):
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.on_hook("on_thinking")
        arbiter.on_hook("on_idle")
        arbiter.on_hook("on_hearing")
        self.assertEqual(self.screen.calls, [SHOW_THINK, CLEAR, SHOW_LISTEN])

    def test_consecutive_sentences_keep_speaking_face(self):
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.speaking_started()
        self.clock.advance(2)
        self.assertEqual(arbiter.speaking_started(), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [SHOW_SPEAK])

    def test_speaking_end_leaves_other_faces_alone(self):
        # 说话中途报错：报错表情接管，说话结束不能把它清掉。
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.speaking_started()
        arbiter.on_hook("on_error")
        self.assertEqual(arbiter.speaking_ended(), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [SHOW_SPEAK, SHOW_ERROR])

    def test_speaking_respects_manual_and_standing(self):
        arbiter = self.make(effects=FULL_EFFECTS)
        arbiter.manual_play("/emo/manual", None, 1)
        self.assertEqual(arbiter.speaking_started(), {"state": "skipped"})
        self.assertEqual(arbiter.speaking_ended(), {"state": "skipped"})
        arbiter = self.make(effects=FULL_EFFECTS, standing=False)
        self.assertEqual(arbiter.speaking_started(), {"state": "skipped"})
        self.assertEqual(self.screen.calls, [])

    def test_unbound_speaking_is_noop(self):
        arbiter = self.make(effects=EFFECTS)
        arbiter.on_hook("on_thinking")
        self.assertEqual(arbiter.speaking_started(), {"state": "skipped"})
        # 说话没绑表情时，回合结束照常交回思考表情。
        arbiter.on_hook("on_idle")
        self.assertEqual(self.screen.calls, [SHOW_THINK, CLEAR])
        self.assertEqual(self.standing_calls, 1)


class ConcurrencyTests(unittest.TestCase):
    def test_error_and_turn_end_never_interleave(self):
        # agent-core 用两个 create_task 并发发出 on_error 与 on_idle，驱动在两个
        # 线程里处理。无论谁先拿到锁，屏幕调用都不能交错，报错表情都会播出。
        for _ in range(20):
            screen = MemoryFaceScreen(delay=0.005)
            arbiter = FaceArbiter(screen, EFFECTS)
            arbiter.on_hook("on_thinking")
            start = threading.Barrier(2)
            errors = []

            def fire(hook_id):
                try:
                    start.wait()
                    arbiter.on_hook(hook_id)
                except Exception as exc:  # pragma: no cover - surfaced below
                    errors.append(exc)

            threads = [threading.Thread(target=fire, args=(h,)) for h in ("on_error", "on_idle")]
            for t in threads:
                t.start()
            for t in threads:
                t.join(5)
            self.assertEqual(errors, [])
            self.assertFalse(screen.overlapped)
            self.assertIn(SHOW_ERROR, screen.calls)
            self.assertIn(screen.calls[1:], ([SHOW_ERROR], [CLEAR, SHOW_ERROR]))

    def test_delayed_standing_check_cannot_land_after_turn_end(self):
        # PR #716 评审：思考钩子卡在站立 RPC 上时，后到的 on_idle 不能先把屏幕交回，
        # 否则思考表情会在回合结束后才放上去、一直循环到下一轮。
        screen = MemoryFaceScreen()
        entered, release = threading.Event(), threading.Event()
        calls = {"n": 0}

        def slow_standing():
            calls["n"] += 1
            if calls["n"] == 2:           # 第 1 次给唤醒，第 2 次是思考：卡住
                entered.set()
                release.wait(5)
            return True

        arbiter = FaceArbiter(screen, EFFECTS, standing=slow_standing)
        arbiter.on_hook("on_kws_wakeup")
        thinking = threading.Thread(target=arbiter.on_hook, args=("on_thinking",))
        thinking.start()
        self.assertTrue(entered.wait(5))
        idle = threading.Thread(target=arbiter.on_hook, args=("on_idle",))
        idle.start()
        time.sleep(0.1)                   # 让 on_idle 去抢锁
        release.set()
        thinking.join(5)
        idle.join(5)
        self.assertEqual(screen.calls, [SHOW_WAKE, SHOW_THINK, CLEAR])
        self.assertFalse(arbiter.info()["screen_owned"])

    def test_skip_counter_is_thread_safe(self):
        arbiter = FaceArbiter(MemoryFaceScreen(), None)
        threads = [threading.Thread(target=lambda: [arbiter.on_hook("on_thinking") for _ in range(200)])
                   for _ in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(5)
        self.assertEqual(arbiter.info()["skipped"], 800)


class FakeRpc:
    """A3Rpc 的替身：记录 play_emoticon / stop_emoticon，可按调用拒绝。"""

    def __init__(self):
        self.calls = []
        self.reject = None  # callable(call) -> bool

    def _record(self, call):
        if self.reject is not None and self.reject(call):
            raise Rejected(call[0])
        self.calls.append(call)
        return {"header": {"code": "0"}, "state": "CommonState_UNKNOWN"}

    def play_emoticon(self, e_path, e_id, repeat, priority):
        return self._record(("play", e_path, e_id, repeat, priority))

    def stop_emoticon(self, priority):
        return self._record(("stop", priority))


class SkillPilotFaceScreenTests(unittest.TestCase):
    def setUp(self):
        self.rpc = FakeRpc()
        self.screen = SkillPilotFaceScreen(self.rpc)

    def test_loop_maps_to_robot_minus_one(self):
        out = self.screen.show("/emo/think", None, 0)
        self.assertEqual(self.rpc.calls, [("play", "/emo/think", -1, -1, 440)])
        self.assertEqual(out["robot_state"], "CommonState_UNKNOWN")
        self.assertTrue(self.screen.loop_active)

    def test_one_shot_forwards_e_id_and_repeat(self):
        self.screen.show("/emo/wake", 15, 2)
        self.assertEqual(self.rpc.calls, [("play", "/emo/wake", 15, 2, 440)])
        self.assertFalse(self.screen.loop_active)

    def test_clear_after_loop_resends_once_then_stops(self):
        # 量产固件上 StopEmoticon 停不掉循环（12-07/08 实测），靠同一文件 repeat 1 收尾。
        self.screen.show("/emo/think", 7, 0)
        out = self.screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/think", 7, 1, 440), ("stop", 440)])
        self.assertTrue(out["loop_ended"])
        self.assertFalse(self.screen.loop_active)

    def test_clear_after_one_shot_only_stops(self):
        self.screen.show("/emo/wake", None, 1)
        out = self.screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("stop", 440)])
        self.assertFalse(out["loop_ended"])

    def test_one_shot_after_loop_forgets_loop(self):
        # 别的文件会立刻替换循环、播完回原厂；收尾不能把旧循环再发出来。
        self.screen.show("/emo/think", None, 0)
        self.screen.show("/emo/wake", None, 1)
        self.screen.clear()
        self.assertEqual(self.rpc.calls[2:], [("stop", 440)])

    def test_rejected_show_keeps_previous_loop(self):
        self.screen.show("/emo/think", None, 0)
        self.rpc.reject = lambda call: call[0] == "play"
        with self.assertRaises(Rejected):
            self.screen.show("/emo/wake", None, 1)
        self.assertTrue(self.screen.loop_active)

    def test_rejected_resend_keeps_loop_for_retry(self):
        self.screen.show("/emo/think", None, 0)
        self.rpc.reject = lambda call: call[0] == "play" and call[3] == 1
        with self.assertRaises(Rejected):
            self.screen.clear()
        self.assertTrue(self.screen.loop_active)
        self.assertEqual(len(self.rpc.calls), 1)
        self.rpc.reject = None
        self.screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/think", -1, 1, 440), ("stop", 440)])

    def test_idle_clip_replaces_loop_instead_of_resending(self):
        # 配了原厂默认动画：收尾直接切过去（换文件立即替换），不等循环播完当前一遍。
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/factory_idle")
        screen.show("/emo/think", None, 0)
        out = screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/factory_idle", -1, 1, 440), ("stop", 440)])
        self.assertTrue(out["loop_ended"])
        self.assertFalse(screen.loop_active)

    def test_idle_clip_not_used_for_one_shot(self):
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/factory_idle")
        screen.show("/emo/wake", None, 1)
        screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("stop", 440)])

    def test_idle_hold_loops_idle_clip_and_keeps_it(self):
        # idle_hold：收尾把 idle_e_path 循环播下去，不调 Stop、不回原厂画面。
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/neutral", idle_hold=True)
        screen.show("/emo/think", None, 0)
        out = screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/neutral", -1, -1, 440)])
        self.assertTrue(out["idle_held"])
        self.assertFalse(out["loop_ended"])
        self.assertTrue(screen.idle_active)
        self.assertTrue(screen.loop_active)

    def test_idle_hold_after_one_shot_still_switches(self):
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/neutral", idle_hold=True)
        screen.show("/emo/wake", None, 1)
        screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/neutral", -1, -1, 440)])
        self.assertTrue(screen.idle_active)

    def test_idle_hold_clear_when_already_resting_is_idempotent(self):
        # 每轮结束都会调 clear；已经停在中性脸上时不能再发一次，否则动画重启。
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/neutral", idle_hold=True)
        screen.show("/emo/think", None, 0)
        screen.clear()
        before = list(self.rpc.calls)
        out = screen.clear()
        self.assertEqual(self.rpc.calls, before)
        self.assertTrue(out["idle_held"])
        self.assertTrue(screen.idle_active)

    def test_idle_hold_without_idle_path_falls_back(self):
        screen = SkillPilotFaceScreen(self.rpc, idle_hold=True)
        self.assertFalse(screen.idle_hold)
        screen.show("/emo/think", None, 0)
        screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/think", -1, 1, 440), ("stop", 440)])
        self.assertFalse(screen.idle_active)

    def test_idle_hold_rejected_switch_keeps_state_for_retry(self):
        screen = SkillPilotFaceScreen(self.rpc, idle_e_path="/emo/neutral", idle_hold=True)
        screen.show("/emo/think", None, 0)
        self.rpc.reject = lambda call: call[0] == "play"
        with self.assertRaises(Rejected):
            screen.clear()
        self.assertFalse(screen.idle_active)
        self.assertTrue(screen.loop_active)
        self.rpc.reject = None
        screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/neutral", -1, -1, 440)])
        self.assertTrue(screen.idle_active)

    def test_rejected_stop_after_resend_retries_stop_only(self):
        self.screen.show("/emo/think", None, 0)
        self.rpc.reject = lambda call: call[0] == "stop"
        with self.assertRaises(Rejected):
            self.screen.clear()
        self.assertFalse(self.screen.loop_active)
        self.rpc.reject = None
        self.screen.clear()
        self.assertEqual(self.rpc.calls[1:], [("play", "/emo/think", -1, 1, 440), ("stop", 440)])


if __name__ == "__main__":
    unittest.main()
