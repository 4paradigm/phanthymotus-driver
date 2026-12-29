"""Bumi high-level playback of operator-verified waist recordings only.

No direct joint command or whole-body turn. A slot is not an angle command:
the operator has to verify the actual recording on this particular robot.
"""
import re
import time

import waist_check


def bindings(raw):
    if not isinstance(raw, str) or len(raw) > 256:
        raise ValueError("请填写已核实的角度=示教编号，留空关闭实机")
    if not raw.strip():
        return {}
    mapping = {}
    for pair in raw.replace("，", ",").split(","):
        match = re.fullmatch(r"([+-]?[0-9]{1,2}(?:\.[0-9]{1,2})?)\s*=\s*([0-9]{1,5})", pair.strip())
        if not match:
            raise ValueError("格式为角度=示教编号，多组用逗号分开")
        angle, slot = float(match[1]), int(match[2])
        if not 0 < abs(angle) <= 90 or not 0 <= slot <= 65535:
            raise ValueError("角度须为非零的 ±90° 以内数值，编号为 0 至 65535")
        if slot in mapping.values() or angle in mapping:
            raise ValueError("角度和示教编号均不能重复")
        mapping[angle] = slot
    return mapping


def validate(report, previous=None):
    if report.get("state") != "sampled" or report.get("steady") is not True:
        raise ValueError("无法确认连续静止反馈，请检查站姿、控制模式、电机状态及时间戳")
    stamp = report["standing_screen"]["last_arrival_ns"]
    if not 0 <= time.monotonic_ns() - stamp <= 500_000_000:
        raise ValueError("关节反馈过期")
    if not report["writer_id"] or not 0 < report["first_stamp"] < report["last_stamp"]:
        raise ValueError("状态来源或时间戳异常")
    if previous and (report["writer_id"] != previous["writer_id"] or
                     report["first_stamp"] <= previous["last_stamp"]):
        raise ValueError("状态来源改变或时间戳未前进")
    low, high = report["waist_range_deg"]
    if not -91 <= low <= high <= 91:
        raise ValueError("腰角范围无效")


def matches(report, angle, tolerance):
    return all(abs(sample - angle) <= tolerance for sample in report["waist_range_deg"])


class Playback:
    """Retain chassis ownership while the vendor holds a recorded pose."""

    def __init__(self, loco, high, lock):
        self.loco = loco
        self.high = high
        self.lock = lock
        self.previous = None
        self.entered = False
        self.tolerance = None

    def _mode(self):
        mode = self.high.get_mode()
        if type(mode) is not int or mode not in (2, 23):
            raise ValueError("原厂模式不允许本次操作，请现场核对")
        return mode

    def _release(self):
        self.loco.release_waist()
        self.previous = None
        self.entered = False

    def execute(self, action, target, slot, cancel, result):
        reset = action == "reset"
        if reset != bool(self.previous):
            raise ValueError("仅可退出本卡的示教，请核对当前任务")
        if not reset:
            self.loco.reserve_waist()
        try:
            self._perform(reset, target, slot, cancel, result)
        finally:
            # Uncertain writes and unverified returns keep the interlock.
            if not reset and self.previous is None:
                self._release()

    def _perform(self, reset, target, slot, cancel, result):
        pre = waist_check.capture(cancel)
        validate(pre, self.previous)
        initial = self._mode()
        if pre["workmodes"] != [initial]:
            raise ValueError("控制器与实时模式不一致")
        result["start_angle_deg"] = pre["last_waist_deg_right_positive"]
        if not reset:
            self.tolerance = min(2., abs(target) / 3)
            if initial != 2 or pre["standing_screen"]["passed"] is not True:
                raise ValueError("仅允许从模式 2 的静止站姿开始")
            if not matches(pre, 0, self.tolerance):
                raise ValueError("起始腰角不在正中，请先现场核对")
        elif initial == 2:
            if not matches(pre, 0, self.tolerance):
                raise ValueError("已退出示教但腰角未回正，请现场核对")
            with self.lock:
                validate(pre, self.previous)
                if cancel.is_set():
                    raise ValueError("回正核验已中断")
                self._release()
            result.update(measured_deg=pre["last_waist_deg_right_positive"], angle_verified=True)
            return
        elif not self.entered:
            raise ValueError("无法确认当前播放归属，不会中断其他任务")

        # A controller read can stall. Let a concurrent stop cancel this
        # request, then recheck freshness inside the actual publish lock.
        if self._mode() != initial:
            raise ValueError("控制模式已改变")

        def guard():
            validate(pre, self.previous)
            if cancel.is_set():
                raise ValueError("请求已取消")
            self.previous = pre
            result["hardware_command"] = True  # attempted, including ambiguous SDK failures

        # Cancel and the final guarded event have a single order. No lock is
        # held during DDS capture, mode polling or the completion callback.
        with self.lock:
            self.loco.waist_event("WALK" if reset else "PLAYTEACH", slot, guard)
        expected = 2 if reset else 23
        deadline = time.monotonic() + 3.
        while self._mode() != expected:
            if time.monotonic() >= deadline:
                raise ValueError("未确认原厂模式切换，禁止重复执行")
            time.sleep(.05)
        with self.lock:
            self.entered = not reset
        if cancel.is_set():
            raise ValueError("已停止核验，请现场检查示教状态")
        post = waist_check.capture(cancel)
        validate(post, pre)
        if post["workmodes"] != [expected] or self._mode() != expected:
            raise ValueError("动作后的实时模式不一致")
        result["measured_deg"] = post["last_waist_deg_right_positive"]
        tolerance = self.tolerance
        if not matches(post, target, tolerance):
            raise ValueError(f"反馈腰角 {result['measured_deg']:.2f}° 未达到目标 {target:g}°")
        with self.lock:
            validate(post, pre)
            if cancel.is_set():
                raise ValueError("核验已中断")
            self.previous = post
            if reset:
                self._release()
        result.update(angle_verified=True, tolerance_deg=tolerance)
