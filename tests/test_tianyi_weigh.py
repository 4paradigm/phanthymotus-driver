"""天轶 weigh 卡：测量（去皮、称重、校准、拒绝条件）和动作（prepare / weigh / reset / read）。

WeighEngine 不依赖 ROS，这里用假时钟按 100 Hz 喂合成数据，手臂和手指的指令发到假发布者，
假手臂按 0.3 rad/s 逼近目标。数值取自 2026-11-23 右手可行性测试：托举姿态下零点约
(−4.743, 26.164, −10.002) N，物体重力在传感器系约沿 +y，原始读数偏高约 DEFAULT_SCALE 倍。

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tianyi_weigh.py -q
"""

from __future__ import annotations

import ast
import json
import math
import random
import re
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "x-humanoid" / "tianyi2.0"
sys.path.insert(0, str(BUNDLE))

import weigh  # noqa: E402

G = weigh.G
F0 = (-4.743, 26.164, -10.002, 0.10, -0.20, 0.05)
UNIT = (0.03, 0.996, 0.07)
POSE_DEG = (5.0, 5.6, 0.0, -90.0, -90.0, 9.0, 0.1)
REST_DEG = [0.0] * 7
RATED = [weigh.RATED_CURRENT_A[i] for i in weigh.ARM_JOINT_IDS["right"]]


class Rig:
    """假机器人：假时钟 + 100 Hz 力数据 + 100 Hz 关节状态。sleep 推进时钟并产生数据。

    手臂指令（publish_arm）让对应手臂以 0.3 rad/s 逼近目标；手指指令（publish_hand）只记录。
    """

    def __init__(self, tmp_path, **cfg):
        self.t = 1000.0
        self.wall = 1_763_000_000.0
        self.mass = 0.0              # 右手掌上物体真实质量（kg）
        self.mass_left = 0.0
        self.gain = weigh.DEFAULT_SCALE
        self.lever = 0.12
        self.noise = 0.02
        self.arm = {"right": list(POSE_DEG), "left": [1.0, 2.0, 0.0, -5.0, 0.0, 0.0, 0.0]}
        self.target = {"right": None, "left": None}
        self.external_speed = 0.0    # 别的程序在驱动手臂时的关节速度
        self.stuck = False
        self.arm_cmds = []           # [(targets, speed)]
        self.hand_cmds = []          # [(side, percents)]
        self.order = []              # ("arm", sides) / ("hand", side, shape)
        self.current_ratio = 0.1
        self.error = 0
        self.force_on = True
        self.rng = random.Random(7)
        self.events = []             # (t, fn)：在假时钟到达 t 时执行
        cfg.setdefault("state_file", str(tmp_path / "weigh.json"))
        # 假传感器是纯比例（gain），默认不套轻物体修正表；修正表有专门的测试
        cfg.setdefault("low_load_correction", {})
        self.logs = []
        self.engine = weigh.WeighEngine(cfg, clock=lambda: self.t, wall=lambda: self.wall,
                                        sleep=self.advance, log=self.logs.append,
                                        publish_arm=self.publish_arm, publish_hand=self.publish_hand)

    def publish_arm(self, targets, speed):
        self.arm_cmds.append(({s: list(v) for s, v in targets.items()}, speed))
        self.order.append(("arm", tuple(sorted(targets))))
        for s, v in targets.items():
            self.target[s] = list(v)

    def publish_hand(self, side, percents):
        self.hand_cmds.append((side, list(percents)))
        shape = "cup" if percents[0] > 0 else "open"
        self.order.append(("hand", side, shape))

    def at(self, delay, fn):
        self.events.append((self.t + delay, fn))

    def advance(self, dt: float) -> None:
        steps = max(1, int(round(dt / 0.01)))
        for _ in range(steps):
            self.t += 0.01
            self.wall += 0.01
            for ev in [e for e in self.events if e[0] <= self.t]:
                self.events.remove(ev)
                ev[1]()
            if self.force_on:
                for side, mass in (("right", self.mass), ("left", self.mass_left)):
                    w = mass * G * self.gain
                    f = [F0[i] + w * UNIT[i] + self.rng.gauss(0, self.noise) for i in range(3)]
                    df = [w * u for u in UNIT]
                    r = (self.lever, 0.0, 0.0)
                    tq = [F0[3] + r[1] * df[2] - r[2] * df[1],
                          F0[4] + r[2] * df[0] - r[0] * df[2],
                          F0[5] + r[0] * df[1] - r[1] * df[0]]
                    self.engine.add_force(side, f + tq)
            step = math.degrees(0.3) * 0.01
            entries = []
            for side in ("right", "left"):
                cur, target = self.arm[side], self.target[side]
                moving = False
                if target is not None and not self.stuck:
                    for i in range(7):
                        d = target[i] - cur[i]
                        if abs(d) > 1e-9:
                            moving = True
                            cur[i] += max(-step, min(step, d))
                spd = 0.3 if moving else self.external_speed
                for i, mid in enumerate(weigh.ARM_JOINT_IDS[side]):
                    entries.append((mid, math.radians(cur[i]), spd, self.current_ratio * RATED[i], self.error))
            self.engine.add_motor_status(entries)

    def warm(self, seconds=4.0):
        self.advance(seconds)

    @property
    def pose(self):
        return self.arm["right"]


@pytest.fixture
def rig(tmp_path):
    r = Rig(tmp_path)
    r.warm()
    return r


def test_tare_then_weigh_matches_known_masses(rig):
    assert rig.engine.tare({"side": "right"})["state"] == "tared"
    for mass in (0.21, 0.59, 1.0):
        rig.mass = mass
        rig.warm()
        res = rig.engine.weigh({"side": "right"})
        assert res["state"] == "weighed" and res["valid"], res
        # 默认 scale = 模拟增益，因此应还原真实质量
        assert res["mass_kg"] == pytest.approx(mass, abs=0.005)
        assert res["raw_kg"] == pytest.approx(mass * weigh.DEFAULT_SCALE, abs=0.006)
        assert res["calibrated"] is False and "uncalibrated_default_scale" in res["warnings"]
        assert res["lever_arm_m"] == pytest.approx(0.12, abs=0.01)
        assert res["experimental"] is True


def test_weigh_immediately_after_placing_uses_fresh_data(rig):
    """回归：不能拿调用之前缓冲区里的空载窗口当结果。"""
    rig.engine.tare({})
    rig.warm()
    rig.mass = 0.59           # 刚放上就调用
    res = rig.engine.weigh({})
    assert res["valid"] and res["mass_kg"] == pytest.approx(0.59, abs=0.005)


def test_object_placed_during_weigh_waits_for_new_stable_window(rig):
    rig.engine.tare({})
    rig.warm()
    t0 = rig.t
    rig.events.append((t0 + 1.2, lambda: setattr(rig, "mass", 0.59)))
    res = rig.engine.weigh({})
    assert res["valid"] and res["mass_kg"] == pytest.approx(0.59, abs=0.005)
    assert rig.t - t0 >= 1.2 + 3.0 - 0.3


def test_weigh_requires_tare(rig):
    res = rig.engine.weigh({})
    assert res["state"] == "error" and res["code"] == "not_tared"


def test_tare_expires(tmp_path):
    rig = Rig(tmp_path, tare_ttl_s=10)
    rig.warm()
    rig.engine.tare({})
    rig.advance(11)
    res = rig.engine.weigh({})
    assert res["code"] == "tare_expired"


def test_empty_hand_reads_below_resolution(rig):
    rig.engine.tare({})
    rig.warm()
    res = rig.engine.weigh({})
    assert res["valid"] and res["mass_kg"] < 0.02
    assert "below_resolution" in res["warnings"]


def test_unstable_force_times_out(rig):
    rig.engine.tare({})
    rig.noise = 1.0           # 物体在晃
    res = rig.engine.weigh({"timeout_s": 5})
    assert res["state"] == "error" and res["code"] == "not_stable"
    assert res["timed_out"] and "force_unstable" in res["reasons"]
    assert res["valid"] is False


def test_pose_change_invalidates(rig):
    rig.engine.tare({})
    rig.pose[6] += 2.0        # 腕 roll 被压下 2°（阈值 1.5°）
    rig.mass = 0.5
    rig.warm()
    res = rig.engine.weigh({})
    assert res["state"] == "weighed" and res["valid"] is False
    assert "pose_changed" in res["reasons"]
    assert res["max_joint_dev_deg"] == pytest.approx(2.0, abs=0.01)


def test_small_pose_change_is_tolerated(rig):
    rig.engine.tare({})
    rig.pose[6] -= 1.0        # 1.28 kg 时实测压下 0.76°，必须仍然有效
    rig.mass = 0.5
    rig.warm()
    res = rig.engine.weigh({})
    assert res["valid"], res


def test_joint_error_fails_fast(rig):
    rig.engine.tare({})
    rig.error = 3
    rig.warm(1)
    t0 = rig.t
    res = rig.engine.weigh({"timeout_s": 15})
    assert res["state"] == "error" and "joint_error" in res["reasons"]
    assert rig.t - t0 < 1.0


def test_moving_arm_is_not_stable(rig):
    rig.engine.tare({})
    rig.external_speed = 0.2
    res = rig.engine.weigh({"timeout_s": 4})
    assert res["code"] == "not_stable" and "joint_moving" in res["reasons"]


def test_high_current_invalidates(rig):
    rig.engine.tare({})
    rig.current_ratio = 0.65
    rig.mass = 0.5
    rig.warm()
    res = rig.engine.weigh({})
    assert res["valid"] is False and "current_high" in res["reasons"]


def test_current_up_to_60_percent_is_valid(rig):
    rig.engine.tare({})
    rig.current_ratio = 0.55
    rig.mass = 0.5
    rig.warm()
    assert rig.engine.weigh({})["valid"]


def test_no_fixed_weight_limit_by_default(rig):
    rig.engine.tare({})
    rig.mass = 2.0
    rig.warm()
    res = rig.engine.weigh({})
    assert res["valid"] and res["mass_kg"] == pytest.approx(2.0, abs=0.01)


def test_optional_fixed_load_limit(tmp_path):
    rig = Rig(tmp_path, load_limit_kg=1.0)
    rig.warm()
    rig.engine.tare({})
    rig.mass = 1.3
    rig.warm()
    res = rig.engine.weigh({})
    assert res["valid"] is False and "over_load_limit" in res["reasons"]
    assert res["mass_kg"] == pytest.approx(1.3, abs=0.01)


def test_force_dropout_is_detected(rig):
    rig.engine.tare({})
    rig.force_on = False
    res = rig.engine.weigh({"timeout_s": 3})
    assert res["state"] == "error"
    assert "force_stream_stale" in res["reasons"]


def test_no_data_at_all_fails_after_grace(tmp_path):
    rig = Rig(tmp_path)
    rig.engine._tare["right"] = {"F": list(F0), "q": [0] * 7, "t": rig.t, "wall": rig.wall}
    rig.force_on = False
    res = rig.engine.weigh({"timeout_s": 15})
    assert res["state"] == "error" and "no_force_data" in res["reasons"]
    assert res["timed_out"] is False


def test_calibrate_with_known_mass_persists(rig, tmp_path):
    rig.gain = 1.05
    rig.engine.tare({})
    rig.mass = 0.59
    rig.warm()
    res = rig.engine.calibrate({"known_mass_kg": 0.59})
    assert res["state"] == "calibrated", res
    assert res["scale"] == pytest.approx(1.05, abs=0.01)
    assert res["old_scale"] == pytest.approx(weigh.DEFAULT_SCALE)
    saved = json.loads((tmp_path / "weigh.json").read_text())
    assert saved["sides"]["right"]["source"] == "measured"
    assert saved["sides"]["right"]["reference_mass_kg"] == 0.59

    w = rig.engine.weigh({})
    assert w["calibrated"] is True and w["scale_source"] == "measured"
    assert w["mass_kg"] == pytest.approx(0.59, abs=0.005)

    # 重启后仍然有效
    again = weigh.WeighEngine({"state_file": str(tmp_path / "weigh.json")}, log=lambda m: None)
    assert again.scale_info("right")["scale"] == pytest.approx(1.05, abs=0.01)
    assert again.scale_info("right")["calibrated"] is True


def test_calibrate_manual_scale(rig, tmp_path):
    res = rig.engine.calibrate({"scale": 1.02})
    assert res["state"] == "calibrated" and res["scale_source"] == "manual"
    assert rig.engine.scale_info("right")["scale"] == 1.02
    # 手动设定不需要去皮
    assert rig.engine._tare["right"] is None


@pytest.mark.parametrize("args,code", [
    ({}, "bad_arguments"),
    ({"scale": 1.0, "known_mass_kg": 0.5}, "bad_arguments"),
    ({"scale": 1.3}, "scale_out_of_range"),
    ({"scale": "abc"}, "bad_arguments"),
    ({"known_mass_kg": 0.1}, "bad_arguments"),
    ({"known_mass_kg": 5.0}, "bad_arguments"),
    ({"side": "middle", "scale": 1.0}, "bad_side"),
    ({"side": "both", "known_mass_kg": 0.5}, "bad_arguments"),
])
def test_calibrate_rejects_bad_input(rig, tmp_path, args, code):
    res = rig.engine.calibrate(args)
    assert res["state"] == "error" and res["code"] == code
    assert not (tmp_path / "weigh.json").exists()


def test_calibrate_rejects_implausible_scale(rig, tmp_path):
    rig.engine.tare({})
    rig.mass = 0.59
    rig.warm()
    res = rig.engine.calibrate({"known_mass_kg": 0.40})   # 填错重量 → scale≈1.6
    assert res["code"] == "scale_out_of_range"
    assert rig.engine.scale_info("right")["calibrated"] is False
    assert not (tmp_path / "weigh.json").exists()


def test_corrupt_state_file_falls_back_to_default(tmp_path):
    p = tmp_path / "weigh.json"
    p.write_text('{"version":1,"sides":{"right":{"scale":5}}}')
    e = weigh.WeighEngine({"state_file": str(p)}, log=lambda m: None)
    assert e.scale_info("right")["scale"] == pytest.approx(weigh.DEFAULT_SCALE)
    p.write_text("not json")
    e = weigh.WeighEngine({"state_file": str(p)}, log=lambda m: None)
    assert e.scale_info("right")["calibrated"] is False


def test_retare_with_object_on_hand_warns(rig):
    rig.engine.tare({})
    rig.mass = 0.3
    rig.warm()
    res = rig.engine.tare({})
    assert "differs_from_previous_tare" in res["warnings"]


def test_disabled_side_is_rejected(tmp_path):
    rig = Rig(tmp_path, sides=["right"])
    rig.warm()
    with pytest.raises(ValueError):
        rig.engine.weigh({"side": "left"})
    with pytest.raises(ValueError):
        rig.engine.weigh({"side": "both"})




def test_read_reports_state_without_blocking(rig):
    r0 = rig.engine.read({})
    assert r0["sides"]["right"]["tare"] == "not_tared" and r0["sides"]["right"]["ready"] is False
    rig.engine.tare({})
    rig.mass = 0.5
    rig.warm(1)
    t0 = rig.t
    r = rig.engine.read({})
    assert rig.t == t0
    assert r["sides"]["right"]["tare"] == "ok"
    assert r["sides"]["right"]["palm_load_kg"] == pytest.approx(0.5, abs=0.02)


# ── 常量与 device.py 一致 ────────────────────────────────────────────────────

def _device_literal(name):
    tree = ast.parse((BUNDLE / "device.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Assign, ast.AnnAssign)):
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            if any(getattr(t, "id", None) == name for t in targets):
                return ast.literal_eval(node.value)
    raise AssertionError(f"{name} not found in device.py")


def test_constants_match_device():
    """本模块不依赖 rclpy，所以额定电流和关节限位各留一份；两份不能慢慢走样。"""
    assert weigh.RATED_CURRENT_A == {k: v for k, v in _device_literal("_RATED_MOTOR_CURRENT_A").items()
                                     if k in weigh.RATED_CURRENT_A}
    tree = ast.parse((BUNDLE / "device.py").read_text(encoding="utf-8"))
    arm = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == "ArmPlugin")
    limits = {t.id: ast.literal_eval(n.value) for n in arm.body if isinstance(n, ast.Assign)
              for t in n.targets if getattr(t, "id", "").endswith("_POSE_LIMITS")}
    assert [list(x) for x in limits["_LEFT_POSE_LIMITS"]] == [list(x) for x in weigh.JOINT_LIMITS_DEG["left"]]
    assert [list(x) for x in limits["_RIGHT_POSE_LIMITS"]] == [list(x) for x in weigh.JOINT_LIMITS_DEG["right"]]


def test_targets_outside_joint_limits_are_refused_at_startup(tmp_path):
    with pytest.raises(ValueError):
        Rig(tmp_path, pose_deg=[5.0, 5.6, 0.0, -160.0, -90.0, 9.0, 0.1])


# ── prepare / weigh / reset ─────────────────────────────────────────────────

@pytest.fixture
def hanging(tmp_path):
    r = Rig(tmp_path)
    r.arm["right"] = list(REST_DEG)
    r.arm["left"] = list(REST_DEG)
    r.warm()
    return r


def _prepare(rig, **args):
    return rig.engine.prepare({"side": "right", **args})


def test_prepare_raises_forearm_then_turns_palm_up_cups_and_tares(hanging):
    res = _prepare(hanging)
    assert res["state"] == "ready", res
    arm = [c[0]["right"] for c in hanging.arm_cmds]
    # 先抬肘、腕 yaw 保持出发值（掌心朝内），再转腕到托举姿态（掌心朝上）
    assert arm[0][3] == pytest.approx(-90.0) and arm[0][4] == pytest.approx(0.0)
    assert arm[-1] == pytest.approx(list(POSE_DEG))
    assert all(set(c[0]) == {"right"} for c in hanging.arm_cmds), "only the selected arm is commanded"
    assert hanging.order[-1] == ("hand", "right", "cup"), "fingers after the arm, then tare"
    assert hanging.engine.read({})["sides"]["right"]["ready"] is True


def test_prepare_when_already_ready_does_not_move(hanging):
    _prepare(hanging)
    n = len(hanging.arm_cmds)
    res = _prepare(hanging)
    assert res["already_ready"] is True and len(hanging.arm_cmds) == n


def test_prepare_with_object_on_a_raised_palm_does_not_retare(hanging):
    _prepare(hanging)
    hanging.mass = 0.3
    hanging.warm(1)
    hanging.engine._hand["right"] = None          # 例如重启后手型未知：不再是 ready
    res = _prepare(hanging)
    assert res["code"] == "object_on_hand"
    assert hanging.engine._tare["right"] is not None, "the old zero survives"


def test_prepare_refuses_unknown_start_pose(hanging):
    hanging.arm["right"] = [60.0, 0, 0, 0, 0, 0, 0]
    hanging.warm(0.5)
    res = _prepare(hanging)
    assert res["code"] == "unknown_start_pose" and hanging.arm_cmds == []


def test_prepare_from_a_drooped_arm_goes_to_rest_first(hanging):
    hanging.arm["right"] = [0, 0, 0, 0, 0, 25.0, 0]   # 2026-11-27：腕 pitch 坠到 20–35°
    hanging.warm(0.5)
    res = _prepare(hanging)
    assert res["state"] == "ready"
    assert hanging.arm_cmds[0][0]["right"] == pytest.approx(REST_DEG)


@pytest.mark.parametrize("break_it,code", [
    (lambda r: setattr(r, "error", 3), "joint_error"),
    (lambda r: setattr(r, "external_speed", 0.3), "arm_busy"),
    (lambda r: r.engine.add_power_status(True, False, True, r.t), "emergency_stop_active"),
    (lambda r: r.engine.add_power_status(False, False, False, r.t), "robot_power_off"),
])
def test_preflight_refuses_before_any_command(hanging, break_it, code):
    break_it(hanging)
    hanging.warm(0.2)
    if code in ("emergency_stop_active", "robot_power_off"):
        args = (code == "emergency_stop_active", False, code != "robot_power_off", hanging.t)
        hanging.engine.add_power_status(*args)
    res = _prepare(hanging)
    assert res["code"] == code and hanging.arm_cmds == [] and hanging.hand_cmds == []


def test_stale_arm_status_is_refused(hanging):
    hanging.t += 5.0
    res = _prepare(hanging)
    assert res["code"] == "arm_status_unavailable" and hanging.arm_cmds == []


def test_motor_fault_during_motion_holds_at_current_position(hanging):
    hanging.at(1.0, lambda: setattr(hanging, "error", 7))
    res = _prepare(hanging)
    assert res["code"] == "joint_error"
    held = hanging.arm_cmds[-1][0]["right"]
    assert held != pytest.approx(hanging.arm_cmds[0][0]["right"]), "last command is a hold, not the target"


def test_arrive_timeout_holds(hanging):
    hanging.stuck = True
    res = _prepare(hanging)
    assert res["code"] == "arrive_timeout"
    assert hanging.arm_cmds[-1][0]["right"] == pytest.approx(REST_DEG, abs=0.01)


def test_weigh_requires_prepare_and_does_not_move(rig):
    res = rig.engine.weigh_placed({})
    assert res["code"] == "not_ready" and "prepare" in res["error"]
    assert rig.arm_cmds == [] and rig.hand_cmds == []


def test_full_cycle(hanging):
    assert _prepare(hanging)["state"] == "ready"
    n_arm = len(hanging.arm_cmds)
    hanging.at(3.0, lambda: setattr(hanging, "mass", 0.4))
    res = hanging.engine.weigh_placed({})
    assert res["state"] == "weighed" and res["valid"] is True
    assert res["mass_g"] == pytest.approx(400, abs=15)
    assert len(hanging.arm_cmds) == n_arm, "weigh never moves the arm"
    hanging.mass = 0.0
    hanging.warm(1)
    res = hanging.engine.reset({"side": "right"})
    assert res["state"] == "reset" and res["moved"] is True
    assert hanging.arm == {"right": pytest.approx(REST_DEG, abs=0.1), "left": pytest.approx(REST_DEG)}
    assert ("hand", "right", "open") in hanging.order
    assert hanging.engine.read({})["sides"]["right"]["tare"] == "not_tared"


def test_weigh_nothing_placed_is_no_object(hanging):
    _prepare(hanging)
    res = hanging.engine.weigh_placed({"wait_s": 5})
    assert res["code"] == "no_object"


def test_wait_is_capped_below_the_sync_limit(hanging):
    _prepare(hanging)
    t0 = hanging.t
    hanging.engine.weigh_placed({"wait_s": 999})
    assert hanging.t - t0 <= hanging.engine.cfg["max_wait_s"] + 1


def test_object_already_on_palm_is_measured(hanging):
    _prepare(hanging)
    hanging.mass = 0.25
    hanging.warm(1)
    res = hanging.engine.weigh_placed({})
    assert res["state"] == "weighed" and res["mass_g"] == pytest.approx(250, abs=15)


def test_the_previous_object_still_on_the_palm_is_not_weighed_again(hanging):
    """称完不拿走、再 weigh：以前会把上一件当成新的一件再报一次。"""
    _prepare(hanging)
    hanging.mass = 0.3
    hanging.warm(1)
    assert hanging.engine.weigh_placed({})["state"] == "weighed"
    res = hanging.engine.weigh_placed({})
    assert res["code"] == "previous_object_on_hand"
    hanging.mass = 0.0
    hanging.warm(1)
    hanging.at(2.0, lambda: setattr(hanging, "mass", 0.6))
    res = hanging.engine.weigh_placed({})
    assert res["mass_g"] == pytest.approx(600, abs=20)


def test_a_brief_push_while_placing_is_tolerated(hanging):
    """放东西时手腕被推偏一下（超过 1.5° 又回来），以前整个称重就失败了。"""
    _prepare(hanging)
    pose = list(hanging.arm["right"])

    def push():                      # 压住 0.8 秒，比轮询间隔长得多
        hanging.stuck = True
        hanging.arm["right"][6] += 3.0

    def release():
        hanging.stuck = False
        hanging.arm["right"][:] = pose
        hanging.mass = 0.35
    hanging.at(1.0, push)
    hanging.at(1.8, release)
    res = hanging.engine.weigh_placed({})
    assert res["state"] == "weighed", res


def test_a_lasting_pose_change_while_waiting_fails(hanging):
    _prepare(hanging)

    def held_off():                  # 有人一直把手腕压着：位置控制拉不回来
        hanging.stuck = True
        hanging.arm["right"][6] += 3.0
    hanging.at(1.0, held_off)
    res = hanging.engine.weigh_placed({})
    assert res["code"] == "pose_changed_since_tare"


def test_stream_problem_is_not_reported_as_wobbling(hanging):
    _prepare(hanging)
    hanging.mass = 0.3
    hanging.warm(1)
    hanging.at(1.5, lambda: setattr(hanging, "force_on", False))
    res = hanging.engine.weigh({"timeout_s": 4})
    assert res["code"] == "sensor_problem"


def test_reset_with_object_on_palm_does_not_move(hanging):
    _prepare(hanging)
    hanging.mass = 0.2
    hanging.warm(1)
    n = (len(hanging.arm_cmds), len(hanging.hand_cmds))
    res = hanging.engine.reset({})
    assert res["code"] == "object_on_hand"
    assert (len(hanging.arm_cmds), len(hanging.hand_cmds)) == n, "fingers stay up too"


def test_reset_without_zero_needs_the_user_to_confirm_the_palm(hanging):
    _prepare(hanging)
    hanging.engine._tare["right"] = None           # 例如驱动重启
    res = hanging.engine.reset({})
    assert res["code"] == "palm_unknown" and "palm_empty" in res["error"]
    res = hanging.engine.reset({"palm_empty": True})
    assert res["state"] == "reset"


def test_reset_with_arm_already_down_still_opens_the_fingers(hanging):
    """手臂已经垂下、手指还立着（例如用 arm 卡放下的）：以前直接报"好了"，手指没张开。"""
    hanging.engine._hand["right"] = "cup"
    res = hanging.engine.reset({})
    assert res["state"] == "reset" and res["moved"] is False
    assert hanging.order == [("hand", "right", "open")] and hanging.arm_cmds == []


def test_reset_opens_fingers_before_moving_the_arm(hanging):
    _prepare(hanging)
    hanging.order.clear()
    hanging.engine.reset({})
    assert hanging.order[0] == ("hand", "right", "open")
    assert all(o[0] == "arm" for o in hanging.order[1:])


def test_both_hands_prepare_weigh_and_reset_together(hanging):
    res = hanging.engine.prepare({"side": "both"})
    assert res["state"] == "ready", res
    assert {frozenset(c[0]) for c in hanging.arm_cmds} == {frozenset({"left", "right"})}
    assert hanging.arm["left"] == pytest.approx(weigh.WeighEngine._mirror(list(POSE_DEG)), abs=0.1)

    def place():
        hanging.mass, hanging.mass_left = 0.2, 0.3
    hanging.at(2.0, place)
    res = hanging.engine.weigh_placed({"side": "both"})
    assert res["mass_g"] == pytest.approx(500, abs=25)
    hanging.mass = hanging.mass_left = 0.0
    hanging.warm(1)
    assert hanging.engine.reset({"side": "both"})["state"] == "reset"


def test_disabled_side_is_refused_by_actions(tmp_path):
    rig = Rig(tmp_path, sides=["right"])
    rig.warm()
    assert rig.engine.prepare({"side": "left"})["code"] == "bad_side"


# ── 取消 ────────────────────────────────────────────────────────────────────

def test_cancel_mid_motion_holds_once_and_sends_nothing_after(hanging):
    def stop():
        hanging.engine.cancel()
        hanging.engine.hold()
    hanging.at(1.0, stop)
    with pytest.raises(weigh.Cancelled):
        _prepare(hanging)
    held = hanging.arm_cmds[-1][0]["right"]
    n = len(hanging.arm_cmds)
    hanging.warm(2)
    assert len(hanging.arm_cmds) == n and hanging.hand_cmds == []
    assert held != pytest.approx(list(POSE_DEG))


def test_hold_without_motion_sends_nothing(rig):
    assert rig.engine.hold() == {"sent": False} and rig.arm_cmds == []


def test_cancel_before_a_command_means_no_command(hanging):
    hanging.engine.cancel()
    with pytest.raises(weigh.Cancelled):
        _prepare(hanging)
    assert hanging.arm_cmds == []


# ── 卡片定义与接入 ──────────────────────────────────────────────────────────

class _FakeRos2:
    ctx_tianyi = None


def _plugin(tmp_path, **cfg):
    return weigh.WeighPlugin({"state_file": str(tmp_path / "w.json"), **cfg}, "ns", _FakeRos2())


def test_tool_schema(tmp_path):
    tool = _plugin(tmp_path).get_tool()
    schema = tool["inputSchema"]
    assert tool["name"] == "weigh" and tool["type"] == "actuator"
    assert schema["properties"]["action"]["enum"] == ["prepare", "weigh", "reset", "read"]
    assert set(schema["x-action-params"]) == {"prepare", "weigh", "reset", "read"}
    assert schema["x-is-dangerous"] is True
    assert schema["x-completion"]["actions"] == ["prepare", "reset"]
    for moving in ("prepare", "reset"):
        assert schema["x-action-params"][moving]["required"] == ["confirm"]
    assert "confirm" not in schema["x-action-params"]["weigh"]["params"]


def test_card_touches_nothing_but_its_own_topics():
    """一张普通的卡：不调用其他卡、不调 Agent Core 的私有路由，也不往传感器里塞给大模型的指令。"""
    src = (BUNDLE / "weigh.py").read_text(encoding="utf-8")
    for forbidden in ("_dispatch(", "arm_call", "hand_call", "servo_call", "tts", "priority",
                      "instruction", "to_user", "weigh_state", "decision_core"):
        assert forbidden not in src, forbidden
    main = (BUNDLE / "main.py").read_text(encoding="utf-8")
    block = main[main.index('plugins_cfg.get("weigh"'):main.index('plugins_cfg.get("laser_scan"')]
    assert "_dispatch" not in block and "WeighStatePlugin" not in block


def test_moving_actions_need_confirm(tmp_path):
    p = _plugin(tmp_path)
    for action in ("prepare", "reset"):
        res = p.dispatch(action, {})
        assert res["code"] == "confirm_required"
        assert p.dispatch(action, {"confirm": False})["code"] == "confirm_required"


def test_unknown_action_is_not_ours(tmp_path):
    assert _plugin(tmp_path).dispatch("dance", {}) is None


def test_async_action_reports_completion(tmp_path, monkeypatch):
    done = threading.Event()
    seen = []
    p = weigh.WeighPlugin({"state_file": str(tmp_path / "w.json")}, "ns", _FakeRos2(),
                          acp_notify=lambda aid, status, res, tool: (seen.append((aid, status, res, tool)),
                                                                     done.set()))
    monkeypatch.setattr(p, "start", lambda: setattr(p, "_node", object()))
    monkeypatch.setattr(p._engine, "prepare", lambda args: {"state": "error", "code": "joint_error"})
    res = p.dispatch("prepare", {"confirm": True})
    assert res["action_id"].startswith("weigh-prepare-")
    assert done.wait(2)
    aid, status, result, tool = seen[0]
    assert (aid, status, tool) == (res["action_id"], "error", "weigh")
    assert p._busy.acquire(blocking=False), "busy is released after completion"


def test_busy_while_an_action_runs(tmp_path, monkeypatch):
    release = threading.Event()
    p = weigh.WeighPlugin({"state_file": str(tmp_path / "w.json")}, "ns", _FakeRos2(),
                          acp_notify=lambda *a: None)
    monkeypatch.setattr(p, "start", lambda: setattr(p, "_node", object()))
    monkeypatch.setattr(p._engine, "prepare", lambda args: (release.wait(2), {"state": "ready"})[1])
    p.dispatch("prepare", {"confirm": True})
    assert p.dispatch("weigh", {})["code"] == "busy"
    assert p.dispatch("read", {})["state"] == "read", "read never waits"
    release.set()


def test_bundle_registers_weigh_off_by_default():
    import yaml
    cfg = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))
    assert cfg["plugins"]["weigh"]["enabled"] is False
    assert "weigh_state" not in cfg["plugins"]
    cards = (BUNDLE / "driver.yaml").read_text(encoding="utf-8")
    assert re.search(r"name: weigh,\s+type: actuator", cards) and "weigh_state" not in cards
    dockerfile_text = (BUNDLE / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY *.py" in dockerfile_text or "weigh.py" in dockerfile_text


def test_low_load_correction_interpolates(tmp_path):
    rig = Rig(tmp_path, low_load_correction={"right": [[0.1, 1.2], [0.3, 1.1], [0.5, 1.0]]})
    f = rig.engine._low_load_factor
    assert f("right", 0.05) == pytest.approx(1.2)
    assert f("right", 0.2) == pytest.approx(1.15)
    assert f("right", 0.8) == pytest.approx(1.0)
    assert f("left", 0.2) == 1.0
