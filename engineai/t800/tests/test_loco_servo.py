import json
import sys
import time
import types
from pathlib import Path

import pytest
import yaml

T800_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = T800_ROOT.parents[1]
for p in (str(T800_ROOT), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from loco_servo import (
    AXIS_NAMES,
    DEFAULT_EXPECTED_HZ,
    DEFAULT_VX_LIMIT,
    DEFAULT_VY_LIMIT,
    DEFAULT_WZ_LIMIT,
    FOOTPRINT_FRONT,
    FOOTPRINT_HALF_LENGTH,
    FOOTPRINT_HALF_WIDTH,
    FOOTPRINT_HEIGHT,
    FOOTPRINT_REAR,
    VX_ACCEL,
    VY_ACCEL,
    WATCHDOG_MS,
    WZ_ACCEL,
    LocoServoPlugin,
    build_descriptor,
)

from common.control import parse_descriptor


def _base_config(**servo_overrides):
    cfg = {
        "control": {
            "velocity_rate_hz": 50.0,
            "max_vx": 2.0,
            "max_vy": 1.0,
            "max_vyaw": 2.0,
            "locomotion_prepare_duration_sec": 0.0,
            "mode_transition_timeout_sec": 1.0,
            "mode_stand_stabilize_sec": 0.0,
            "stream_watchdog_period_sec": 0.5,
        },
        "topics": {
            "body_velocity": "/motion/body_vel_cmd",
            "motion_request": "/motion/set_motion_state",
            "joint_command": "/hardware/joint_command",
            "joint_override": "/motion/joint_override_command",
            "joint_plan_request": "/motion/joint_motion_plan/request",
        },
        "plugins": {
            "loco_servo": {
                "enabled": True,
                "dry_run": True,
                "rotate_only": False,
                "require_standing": True,
                "expected_hz": DEFAULT_EXPECTED_HZ,
                "max_vx": DEFAULT_VX_LIMIT,
                "max_vy": DEFAULT_VY_LIMIT,
                "max_vyaw": DEFAULT_WZ_LIMIT,
                "repeat_hz": 50.0,
                **servo_overrides,
            }
        },
    }
    return cfg


class FakeClock:
    def __init__(self, start_s: float = 100.0, wall_ms: int = 1_700_000_000_000):
        self.now_s = start_s
        self.wall_ms = wall_ms

    def monotonic(self) -> float:
        return self.now_s

    def wall(self) -> int:
        return self.wall_ms

    def advance(self, seconds: float) -> None:
        self.now_s += seconds
        self.wall_ms += round(seconds * 1000)


class FakeState:
    def __init__(self, task: str = "rl_basic", stale: bool = False, age_sec: float | None = None):
        self.task = task
        self.stale = stale
        self.age_sec = age_sec
        self.available = ["pd_stand", "rl_basic", "walk", "lower_body_balance", "dance"]
        self.raise_on_read = False

    def current_motion(self):
        if self.raise_on_read:
            raise RuntimeError("state backend error")
        return self.task, list(self.available)

    def motion_snapshot(self):
        return self.task, list(self.available), 1

    def joint_positions(self):
        return [0.0] * 25

    def dispatch(self, name: str, _args: dict):
        if self.raise_on_read:
            raise RuntimeError("state dispatch error")
        if name == "motion_state":
            if not self.task:
                return {"state": "no_data", "stale": True}
            age = self.age_sec if self.age_sec is not None else (4.0 if self.stale else 0.02)
            return {
                "current_motion_task": self.task,
                "available_transition_motions": list(self.available),
                "stale": self.stale,
                "age_sec": age,
            }
        return {}


class FakeLoco:
    def __init__(self, moving: bool = False):
        self.moving = moving
        self.attached = None

    def attach_servo(self, servo):
        self.attached = servo

    def motion_active(self):
        return self.moving


class FakePublisher:
    def __init__(self):
        self.calls: list[tuple[float, float, float]] = []
        self.fail_zero = False
        self.fail_motion = False

    def __call__(self, vx: float, vy: float, wz: float) -> None:
        is_zero = vx == 0.0 and vy == 0.0 and wz == 0.0
        if is_zero and self.fail_zero:
            raise RuntimeError("zero publish failed")
        if not is_zero and self.fail_motion:
            raise RuntimeError("motion publish failed")
        self.calls.append((vx, vy, wz))


def _make_cmd(
    values,
    *,
    seq: int = 1,
    clock: FakeClock,
    source: str = "navi",
    ttl_ms: int = 250,
    obs_age_ms: int = 20,
    priority: int = 10,
) -> str:
    now_ms = clock.wall()
    return json.dumps(
        {
            "schema": "motus.control/1",
            "source": source,
            "priority": priority,
            "seq": seq,
            "stamp_ms": now_ms,
            "obs_stamp_ms": now_ms - obs_age_ms,
            "ttl_ms": ttl_ms,
            "mode": "twist",
            "dof": 6,
            "values": list(values),
        }
    )


def _make_plugin(
    *,
    dry_run: bool = False,
    rotate_only: bool = False,
    require_standing: bool = True,
    state: FakeState | None = None,
    loco: FakeLoco | None = None,
    pub: FakePublisher | None = None,
    clock: FakeClock | None = None,
    **extra_servo_cfg,
):
    clock = clock or FakeClock()
    state = state or FakeState()
    loco = loco or FakeLoco()
    pub = pub or FakePublisher()
    opened_topics: list[str] = []

    def opener(topic: str):
        opened_topics.append(topic)
        return object(), object()

    plugin = LocoServoPlugin(
        _base_config(
            dry_run=dry_run,
            rotate_only=rotate_only,
            require_standing=require_standing,
            **extra_servo_cfg,
        ),
        "t800",
        ros2=None,
        state=state,
        loco_plugin=loco,
        velocity_publisher=pub,
        subscriber_opener=opener,
        clock=clock.monotonic,
        wall_clock=clock.wall,
    )
    return plugin, pub, state, loco, clock, opened_topics


# ── Descriptor 契约测试（对照 R1） ────────────────────────────────────────────


def test_descriptor_is_valid_and_matches_twist_contract():
    raw = build_descriptor()
    desc = parse_descriptor(raw)
    assert desc.mode == "twist"
    assert desc.dof == 6
    assert raw["joint_names"] == AXIS_NAMES == ["vx", "vy", "vz", "wx", "wy", "wz"]
    assert "max_velocity" not in raw["limits"]
    assert raw["force_torque"] is None
    assert raw["limits"]["zero_immediate"] is True
    for idx in (2, 3, 4):
        assert raw["limits"]["lower"][idx] == 0.0
        assert raw["limits"]["upper"][idx] == 0.0
    assert raw["limits"]["lower"][0] == -DEFAULT_VX_LIMIT
    assert raw["limits"]["upper"][0] == DEFAULT_VX_LIMIT
    assert raw["limits"]["lower"][1] == -DEFAULT_VY_LIMIT
    assert raw["limits"]["upper"][1] == DEFAULT_VY_LIMIT
    assert raw["limits"]["lower"][5] == -DEFAULT_WZ_LIMIT
    assert raw["limits"]["upper"][5] == DEFAULT_WZ_LIMIT


def test_descriptor_does_not_invent_deadband_by_default_but_supports_configured_deadband():
    default_raw = build_descriptor()
    assert "min_magnitude" not in default_raw["limits"]
    assert "min_magnitude_moving" not in default_raw["limits"]

    calibrated_raw = build_descriptor(
        vx_limit=0.8,
        vy_limit=0.4,
        wz_limit=1.0,
        min_vx=0.25,
        min_vy=0.10,
        min_wz=0.45,
        min_wz_moving=0.05,
    )
    parse_descriptor(calibrated_raw)
    assert calibrated_raw["limits"]["min_magnitude"] == [0.25, 0.10, 0.0, 0.0, 0.0, 0.45]
    assert calibrated_raw["limits"]["min_magnitude_moving"] == [0.25, 0.10, 0.0, 0.0, 0.0, 0.05]
    # max_delta_per_step 不小于死区
    assert calibrated_raw["limits"]["max_delta_per_step"][0] == max(VX_ACCEL, 0.25)
    assert calibrated_raw["limits"]["max_delta_per_step"][1] == max(VY_ACCEL, 0.10)
    assert calibrated_raw["limits"]["max_delta_per_step"][5] == max(WZ_ACCEL, 0.45)

    with pytest.raises(ValueError):
        build_descriptor(vx_limit=0.5, min_vx=0.5)


def test_descriptor_footprint_is_honestly_marked_as_estimate():
    raw = build_descriptor()
    fp = raw["footprint"]
    assert fp["half_width"] == FOOTPRINT_HALF_WIDTH
    assert fp["half_length"] == FOOTPRINT_HALF_LENGTH
    assert fp["front"] == FOOTPRINT_FRONT
    assert fp["rear"] == FOOTPRINT_REAR
    assert fp["height"] == FOOTPRINT_HEIGHT
    assert fp["source"] == "estimate"
    assert fp["arms"] == "at-rest"
    assert DEFAULT_WZ_LIMIT == 0.8


def test_velocity_limits_cannot_exceed_control_ceiling():
    with pytest.raises(ValueError, match="must not exceed control limits"):
        _make_plugin(max_vx=2.5)


# ── 工具 Schema、钩子与默认安全开关 ─────────────────────────────────────────


def test_tool_schema_and_default_toggles():
    plugin, _, _, _, _, _ = _make_plugin(dry_run=True)
    tool = plugin.get_tool()
    assert tool["name"] == "loco_servo"
    assert tool["type"] == "actuator"
    assert tool["multiInstance"] is False
    schema = tool["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert schema["x-resource"] == ["base"]
    assert schema["x-hooks"] == {
        "on_interrupt_motion": {"action": "pause"},
        "on_interrupt_all": {"action": "pause"},
    }
    # 不向 LLM 暴露 start / stop
    assert set(schema["x-action-params"]) == {"pause", "resume"}
    cfg_props = tool["configSchema"]["properties"]
    assert cfg_props["dry_run"]["default"] is True
    assert cfg_props["rotate_only"]["default"] is False
    assert cfg_props["require_standing"]["default"] is True
    for key in ("dry_run", "rotate_only", "require_standing"):
        assert cfg_props[key]["scope"] == "instance"

    # configSchema.default 应动态反映当前生效值（非硬编码常量）
    plugin_live, _, _, _, _, _ = _make_plugin(dry_run=False, rotate_only=True)
    live_props = plugin_live.get_tool()["configSchema"]["properties"]
    assert live_props["dry_run"]["default"] is False
    assert live_props["rotate_only"]["default"] is True


# ── 控制流路由、限幅、看门狗与零速释放 ──────────────────────────────────────


def test_valid_three_axis_command_reaches_publisher_and_pinned_axis_rejected():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False)
    try:
        res = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert res["state"] == "running"

        # vz != 0 必须被 ControlSink 拒绝，而不是静默忽略
        plugin._on_message(_make_cmd([0.1, 0.0, 0.05, 0.0, 0.0, 0.0], seq=1, clock=clock))
        assert pub.calls == []
        assert plugin.dispatch("info", {})["last"]["verdict"] == "REJECTED"

        # 正常 3 轴指令（wz 在 index 5）
        plugin._on_message(_make_cmd([0.12, -0.08, 0.0, 0.0, 0.0, 0.25], seq=2, clock=clock))
        assert pub.calls
        assert pub.calls[0] == pytest.approx((0.12, -0.08, 0.25))

        # 步长钳制：当前 0.12，一步请求 0.90 会先被 max_delta_per_step=0.15 钳到 0.27
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.9, 0.0, 0.0, 0.0, 0.0, 0.0], seq=3, clock=clock))
        assert plugin.dispatch("info", {})["last"]["verdict"] == "CLAMPED"
        assert pub.calls[-1][0] == pytest.approx(0.27)

        # 继续爬坡到 0.42 后再请求超限速度 0.90（0.42+0.15=0.57 > 0.50），必须被硬限幅 REJECTED
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.42, 0.0, 0.0, 0.0, 0.0, 0.0], seq=4, clock=clock))
        assert pub.calls[-1][0] == pytest.approx(0.42)
        before = len(pub.calls)
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.9, 0.0, 0.0, 0.0, 0.0, 0.0], seq=5, clock=clock))
        assert plugin.dispatch("info", {})["last"]["verdict"] == "REJECTED"
        assert all(abs(c[0]) <= DEFAULT_VX_LIMIT for c in pub.calls[before:])
    finally:
        plugin.stop()


def test_zero_immediate_stops_without_ramp_and_watchdog_holds_to_zero():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False)
    try:
        plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        # 步进到较高速度
        plugin._on_message(_make_cmd([0.15, 0.0, 0.0, 0.0, 0.0, 0.30], seq=1, clock=clock))
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.30, 0.0, 0.0, 0.0, 0.0, 0.45], seq=2, clock=clock))
        assert any(c == pytest.approx((0.30, 0.0, 0.45)) for c in pub.calls)

        # 显式零速度立刻发零（不走减速斜坡）
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], seq=3, clock=clock))
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        assert plugin._active_target is None

        # 再次起步后，看门狗超时必须主动发零
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.20], seq=4, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.10, 0.0, 0.20))

        clock.advance((WATCHDOG_MS + 50) / 1000.0)
        plugin._tick()
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        assert plugin._active_target is None
        assert plugin.dispatch("info", {})["holds"] >= 1
    finally:
        plugin.stop()


def test_repeat_thread_refreshes_active_target_and_stops_on_pause():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False, repeat_hz=100.0)
    try:
        plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))
        time.sleep(0.06)
        assert len(pub.calls) >= 2
        assert all(c == pytest.approx((0.10, 0.0, 0.0)) for c in pub.calls)

        res = plugin.dispatch("pause", {})
        assert res["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        count_after_pause = len(pub.calls)
        time.sleep(0.05)
        # 暂停后不再向 /motion/body_vel_cmd 刷消息，避免与 loco 打架
        assert len(pub.calls) == count_after_pause
    finally:
        plugin.stop()


def test_zero_release_failure_is_visible_and_fail_closed():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False)
    try:
        plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))

        pub.fail_zero = True
        paused = plugin.dispatch("pause", {})
        assert paused["state"] == "error"
        assert paused["release_failed"] is True
        assert plugin.motion_active() is True
        info = plugin.dispatch("info", {})
        assert info["state"] == "error"
        assert info["stop_failures"] >= 1
        assert info["release_failed"] is True

        # 恢复发布器后，resume 重试发零确认后恢复正常
        pub.fail_zero = False
        resumed = plugin.dispatch("resume", {})
        assert resumed["state"] == "running"
        assert plugin.motion_active() is False
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
    finally:
        pub.fail_zero = False
        plugin.stop()


# ── 三大热开关（dry_run / rotate_only / require_standing） ───────────────────


def test_dry_run_reaches_neither_motion_nor_stop_and_throttles_logs(capsys):
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=True)
    try:
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert started["dry_run"] is True
        assert started["control_interface"]["dry_run"] is True
        capsys.readouterr()

        # 连续 5 条有浮点微变的非零目标仍只打印首条（彻底消除 10 Hz 导航流刷屏）
        for seq in range(1, 6):
            clock.advance(0.1)
            plugin._on_message(
                _make_cmd([0.10 + seq * 0.01, 0.0, 0.0, 0.0, 0.0, 0.15 + seq * 0.01], seq=seq, clock=clock)
            )
        dry_lines = [
            line for line in capsys.readouterr().out.splitlines() if "DRY RUN BodyVelCmd(" in line
        ]
        assert len(dry_lines) == 1

        # 从非零切换到显式零速时打印转换行
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], seq=6, clock=clock))
        dry_lines = [
            line for line in capsys.readouterr().out.splitlines() if "DRY RUN BodyVelCmd(" in line
        ]
        assert len(dry_lines) == 1

        assert pub.calls == []
        info = plugin.dispatch("info", {})
        assert info["applied"] == 6
        assert info["dry_run_commands"] == 6
        assert info["published"] == 0
        assert info["control_interface"]["dry_run"] is True

        plugin.dispatch("pause", {})
        assert pub.calls == []
    finally:
        plugin.stop()


def test_config_hot_toggles_and_stops_chassis_when_entering_dry_run():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=True)
    try:
        plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        # 拒绝非布尔值
        bad = plugin.dispatch("config", {"dry_run": "false"})
        assert bad["ok"] is False
        assert plugin.dispatch("info", {})["dry_run"] is True

        # 仅更新传入键，忽略无关键
        ok = plugin.dispatch("config", {"dry_run": False, "unknown_key": 123})
        assert ok == {
            "ok": True,
            "state": "running",
            "dry_run": False,
            "rotate_only": False,
            "require_standing": True,
        }

        plugin._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.12, 0.0, 0.0))

        # 运行中切回 dry_run=True 必须立刻发零刹停底盘
        back = plugin.dispatch("config", {"dry_run": True})
        assert back["ok"] is True
        assert back["dry_run"] is True
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        count = len(pub.calls)

        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.1], seq=2, clock=clock))
        assert len(pub.calls) == count
    finally:
        plugin.stop()


def test_rotate_only_zeroes_translation_and_counts_suppressed():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False, rotate_only=True)
    try:
        started = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert started["rotate_only"] is True
        assert started["control_interface"]["rotate_only"] is True

        # 含平移的指令被压成纯转向，计数 +1
        plugin._on_message(_make_cmd([0.12, -0.05, 0.0, 0.0, 0.0, 0.25], seq=1, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.0, 0.0, 0.25))
        assert plugin.dispatch("info", {})["suppressed_translations"] == 1

        # 本就是纯转向的指令不增加抑制计数
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.0, 0.0, 0.0, 0.0, 0.0, 0.20], seq=2, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.0, 0.0, 0.20))
        assert plugin.dispatch("info", {})["suppressed_translations"] == 1
    finally:
        plugin.stop()


# ── 姿态门控与遥测新鲜度 ─────────────────────────────────────────────────────


def test_posture_gate_allows_start_refuses_non_walk_and_stale_then_recovers():
    state = FakeState(task="pd_stand", stale=False)
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False, state=state)
    try:
        # start 不受当前姿态阻塞（与 R1 一致）
        assert plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"

        # pd_stand 拒绝执行
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))
        assert pub.calls == []
        info = plugin.dispatch("info", {})
        assert info["refused"] == 1
        assert "pd_stand" in info["posture_problem"]
        assert info["last"]["verdict"] == "REFUSED"

        # 切到行走态后放行
        state.task = "lower_body_balance"
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.10, 0.0, 0.0))
        assert plugin.dispatch("info", {})["posture_problem"] == ""

        # StatePlugin 判定 motion_state 过期（stale=True）立刻拒收并发零刹停
        state.stale = True
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=3, clock=clock))
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        assert "过期" in plugin.dispatch("info", {})["posture_problem"]

        # 关闭 require_standing 后跳过检查
        plugin.dispatch("config", {"require_standing": False})
        clock.advance(0.1)
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=4, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.10, 0.0, 0.0))
    finally:
        plugin.stop()


# ── 双向互斥、中断组、SafetyControlPlugin.soft_stop 与配置契约 ────────────────


def test_start_and_resume_refused_while_loco_is_moving_and_preempt_pauses_servo():
    loco = FakeLoco(moving=True)
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False, loco=loco)
    try:
        assert loco.attached is plugin
        err = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert err["state"] == "error"
        assert "loco" in err["message"]

        loco.moving = False
        assert plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.10, 0.0, 0.0))

        # 显式命令抢占暂停并立刻发零
        assert plugin.pause_for_explicit_command("loco.move") is True
        assert plugin.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        # 已经暂停再次调用返回 False
        assert plugin.pause_for_explicit_command("loco.move") is False

        # loco 占用时拒绝 resume
        loco.moving = True
        assert plugin.dispatch("resume", {})["state"] == "error"
    finally:
        plugin.stop()


def test_start_requires_input_topic_and_supports_input_topics_fallback():
    plugin, _, _, _, _, opened = _make_plugin(dry_run=True)
    try:
        err = plugin.dispatch("start", {})
        assert err["state"] == "error"
        assert "input_topic" in err["message"]

        ok = plugin.dispatch("start", {"input_topics": ["/actucore/navi/cmd"]})
        assert ok["state"] == "running"
        assert opened == ["/actucore/navi/cmd"]
        assert plugin.dispatch("stop", {})["state"] == "idle"
    finally:
        plugin.stop()


def test_device_locomotion_safe_motion_and_safety_soft_stop_integration(tmp_path):
    # 使用无 ROS stub 加载 device.py 验证真实 LocomotionPlugin / SafeMotionModePlugin / SafetyControlPlugin 集成
    fake_rclpy = types.ModuleType("rclpy")
    fake_node_mod = types.ModuleType("rclpy.node")
    fake_qos_mod = types.ModuleType("rclpy.qos")

    class DummyNode:
        def __init__(self, *_a, **_kw):
            pass

        def create_publisher(self, *_a, **_kw):
            return DummyPub()

        def get_clock(self):
            class _C:
                def now(self):
                    class _T:
                        def to_msg(self):
                            return 0

                    return _T()

            return _C()

    class DummyQoS:
        def __init__(self, **_kw):
            pass

    class DummyRel:
        RELIABLE = 1
        BEST_EFFORT = 2

    class DummyDur:
        VOLATILE = 1
        TRANSIENT_LOCAL = 2

    class DummyHist:
        KEEP_LAST = 1

    fake_std = types.ModuleType("std_msgs")
    fake_std_msg = types.ModuleType("std_msgs.msg")
    fake_std_msg.String = type("String", (), {})
    fake_std_msg.UInt8MultiArray = type("UInt8MultiArray", (), {})

    fake_node_mod.Node = DummyNode
    fake_qos_mod.QoSProfile = DummyQoS
    fake_qos_mod.ReliabilityPolicy = DummyRel
    fake_qos_mod.DurabilityPolicy = DummyDur
    fake_qos_mod.HistoryPolicy = DummyHist

    mod_names = ("rclpy", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg", "device")
    saved = {k: sys.modules.get(k) for k in mod_names}
    sys.modules["rclpy"] = fake_rclpy
    sys.modules["rclpy.node"] = fake_node_mod
    sys.modules["rclpy.qos"] = fake_qos_mod
    sys.modules["std_msgs"] = fake_std
    sys.modules["std_msgs.msg"] = fake_std_msg
    sys.modules.pop("device", None)

    class DummyRos2:
        ctx_robot = object()
        ctx_core = object()

        class _Exec:
            def add_node(self, _n):
                pass

            def remove_node(self, _n):
                pass

        executor_robot = _Exec()
        executor_core = _Exec()

    class DummyPub:
        def __init__(self):
            self.msgs = []

        def publish(self, msg):
            self.msgs.append(msg)

    class DummyBodyVel:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.linear_velocity = []
            self.yaw_velocity = 0.0

    class DummyMotionReq:
        def __init__(self):
            self.target_motion_name = ""

    class DummyOverrideMsg:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.weight = 0.0
            self.joint_indices = []
            self.position = []
            self.velocity = []
            self.feed_forward_torque = []
            self.torque = []
            self.stiffness = []
            self.damping = []

    class DummyJointCmd:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.position = []
            self.velocity = []
            self.feed_forward_torque = []
            self.torque = []
            self.stiffness = []
            self.damping = []
            self.parallel_parser_type = 0

    class DummyLcm:
        def __init__(self):
            self.packets = []

        def publish(self, channel, data):
            self.packets.append((channel, data))

    try:
        import device
        from virtual_gamepad import VirtualGamepadPlugin

        cfg = _base_config(dry_run=False)
        cfg["control"]["override_rate_hz"] = 20.0
        cfg["control"]["low_level_rate_hz"] = 20.0
        cfg["plugins"]["gait"] = {"enabled": True, "basic_motion_states": ["walk", "rl_basic"]}
        cfg["plugins"]["motion_recorder"] = {
            "enabled": True,
            "recordings_dir": str(tmp_path / "recordings"),
        }
        state = FakeState(task="rl_basic")
        ros2 = DummyRos2()

        loco = device.LocomotionPlugin(cfg, "t800", ros2, state)
        loco._message_type = DummyBodyVel
        loco._publisher = DummyPub()
        assert not hasattr(loco, "is_moving")

        safe_mode = device.SafeMotionModePlugin(cfg, "t800", ros2, state)
        safe_mode._message_type = DummyMotionReq
        safe_mode._publisher = DummyPub()

        gait = device.GaitPlugin(cfg, safe_mode, state)
        gait._acp_notify = lambda *_a, **_kw: None

        joint_plan = device.JointPlanPlugin(cfg, "t800", ros2, state)

        class DummyPlanReq:
            REQUEST_CANCEL = 0
            REQUEST_PLAN_EXECUTE = 1
            REQUEST_RESET = 2

            def __init__(self):
                self.request_id = 0
                self.request_type = 0
                self.use_gravity_compensation = False
                self.joint_indices = []
                self.target_positions = []
                self.target_velocities = []
                self.execution_time = 0.0
                self.stiffness = []
                self.damping = []

        joint_plan._request_type = DummyPlanReq
        joint_plan._publisher = DummyPub()

        recorder = device.MotionRecorderPlugin(cfg, "t800", ros2)
        recorder.set_joint_plan(joint_plan)
        recorder.set_reset_controls(state, safe_mode)

        joint_override = device.JointOverridePlugin(cfg, "t800", ros2, state)
        joint_override._message_type = DummyOverrideMsg
        joint_override._publisher = DummyPub()

        joint_bridge = device.JointBridgePlugin(cfg, "t800", ros2, state)
        joint_bridge._message_type = DummyJointCmd
        joint_bridge._publisher = DummyPub()

        vgp = VirtualGamepadPlugin({}, "t800", ros2)
        vgp._lcm = DummyLcm()

        safety = device.SafetyControlPlugin(cfg, "t800", ros2, state)
        safety._body_type = DummyBodyVel
        safety._body_pub = DummyPub()

        clock = FakeClock()
        pub = FakePublisher()
        servo = LocoServoPlugin(
            cfg,
            "t800",
            ros2=None,
            state=state,
            loco_plugin=loco,
            velocity_publisher=pub,
            subscriber_opener=lambda _t: (object(), object()),
            clock=clock.monotonic,
            wall_clock=clock.wall,
        )
        safe_mode.attach_servo(servo)
        gait.attach_servo(servo)
        joint_plan.attach_servo(servo)
        recorder.attach_servo(servo)
        joint_override.attach_servo(servo)
        joint_bridge.attach_servo(servo)
        vgp.attach_servo(servo)
        safety.set_controls([loco, servo])

        # 1. loco.move 抢占正在运行的 loco_servo
        servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        servo._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.10, 0.0, 0.0))

        move_res = loco.dispatch("move", {"vx": 0.2, "vy": 0.0, "vyaw": 0.0, "duration": -1})
        assert move_res["preempted_loco_servo"] is True
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        loco.dispatch("stop_move", {})

        # 2. safety.soft_stop 必须同样刹停 loco_servo（不能只停 LocomotionPlugin）
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2, clock=clock))
        soft = safety.dispatch("soft_stop", {})
        assert "LocoServoPlugin" in soft["stopped_streams"]
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)

        # 3. safe_motion_mode.request_target（dance 等）先暂停 loco_servo
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=3, clock=clock))
        safe_mode.request_target("dance", {"wait": False})
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)

        # 4. 若 loco_servo 零速释放失败，safe_motion_mode 必须拒绝下发切状态指令
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=4, clock=clock))
        pub.fail_zero = True
        before_req = len(safe_mode._publisher.msgs)
        blocked = safe_mode.request_target("dance", {"wait": False})
        assert blocked["state"] == "error"
        assert blocked["code"] == "RELEASE_FAILED"
        assert len(safe_mode._publisher.msgs) == before_req
        pub.fail_zero = False

        # 5. 真实 GaitPlugin 抢占 loco_servo 与 RELEASE_FAILED 拦截
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=5, clock=clock))
        pub.fail_zero = True
        gait_blocked = gait.dispatch("select", {"gait": "balanced"})
        assert gait_blocked["state"] == "error"
        assert gait_blocked["code"] == "RELEASE_FAILED"
        pub.fail_zero = False

        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=6, clock=clock))
        gait_ok = gait.dispatch("select", {"gait": "balanced"})
        assert gait_ok["state"] == "switching"
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        gait.halt()

        # 6. JointOverridePlugin：仅覆盖头部(23,24)不抢占；覆盖腿部(0)则抢占
        state.task = "lower_body_balance"
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=7, clock=clock))
        head_ov = joint_override.dispatch(
            "command", {"joint_indices": [23, 24], "position": [0.0, 0.0], "duration": 0.05}
        )
        assert head_ov["state"] == "running"
        assert servo.dispatch("info", {})["state"] == "running"
        joint_override.stop()

        leg_ov = joint_override.dispatch(
            "command", {"joint_indices": [0], "position": [0.0], "duration": 0.05}
        )
        assert leg_ov["state"] == "running"
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        joint_override.stop()

        # 7. JointBridgePlugin 与 VirtualGamepadPlugin 执行前均抢占 loco_servo
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=8, clock=clock))
        jb_res = joint_bridge.dispatch(
            "command", {"position": [0.0] * 25, "duration": 0.05, "force": True}
        )
        assert jb_res["state"] == "running"
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        joint_bridge.stop()

        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=9, clock=clock))
        vgp_res = vgp.dispatch("sticks", {"left_y": 0.2, "duration": 0.05})
        assert vgp_res["state"] == "running"
        assert vgp.motion_active() is True
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)
        vgp.stop()

        # 8. JointPlanPlugin：仅规划头部不抢占；规划腿部(0)抢占并支持 RELEASE_FAILED 拦截
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=10, clock=clock))
        head_plan = joint_plan.dispatch(
            "plan", {"joint_indices": [23], "target_positions": [0.1], "duration": 0.5}
        )
        assert "request_id" in head_plan
        assert servo.dispatch("info", {})["state"] == "running"
        joint_plan.dispatch("cancel", {"request_id": head_plan["request_id"]})

        pub.fail_zero = True
        leg_plan_err = joint_plan.dispatch(
            "plan", {"joint_indices": [0], "target_positions": [0.1], "duration": 0.5}
        )
        assert leg_plan_err["state"] == "error"
        assert leg_plan_err["code"] == "RELEASE_FAILED"
        pub.fail_zero = False

        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=11, clock=clock))
        leg_plan_ok = joint_plan.dispatch(
            "plan", {"joint_indices": [0], "target_positions": [0.1], "duration": 0.5}
        )
        assert "request_id" in leg_plan_ok
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)

        # 9. MotionRecorderPlugin：play / record_start 抢占并支持 RELEASE_FAILED 拦截
        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=12, clock=clock))
        pub.fail_zero = True
        play_err = recorder.dispatch("play", {"name": "demo"})
        assert play_err["state"] == "error"
        assert play_err["code"] == "RELEASE_FAILED"
        pub.fail_zero = False

        assert servo.dispatch("resume", {})["state"] == "running"
        clock.advance(0.1)
        servo._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.0], seq=13, clock=clock))
        recorder.dispatch("play", {"name": "nonexistent_recording"})
        assert servo.dispatch("info", {})["state"] == "paused"
        assert pub.calls[-1] == (0.0, 0.0, 0.0)

        servo.stop()
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def test_start_accepts_toggles_and_barrier_drops_pre_transition_commands():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=True)
    try:
        # start 透传开关应直接生效
        res = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd", "dry_run": False})
        assert res["state"] == "running"
        assert res["dry_run"] is False

        # 先准备一条在 resume 之前生成的旧帧
        stale_before_resume = _make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.2], seq=1, clock=clock)
        plugin.dispatch("pause", {})
        clock.advance(0.05)
        assert plugin.dispatch("resume", {})["state"] == "running"

        # 恢复后收到暂停前生成的旧帧，必须被 barrier 丢弃，不能驱动底盘
        before_calls = len(pub.calls)
        plugin._on_message(stale_before_resume)
        assert len(pub.calls) == before_calls
        assert plugin.dispatch("info", {})["last"]["verdict"] == "DROPPED"

        # 恢复后的新鲜帧正常放行
        plugin._on_message(_make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.2], seq=2, clock=clock))
        assert pub.calls[-1] == pytest.approx((0.12, 0.0, 0.2))

        # 切入空跑后再切回实机，切回前生成的旧帧同样被 barrier 丢弃
        plugin.dispatch("config", {"dry_run": True})
        stale_before_live = _make_cmd([0.12, 0.0, 0.0, 0.0, 0.0, 0.2], seq=3, clock=clock)
        clock.advance(0.05)
        plugin.dispatch("config", {"dry_run": False})
        before_calls = len(pub.calls)
        plugin._on_message(stale_before_live)
        assert len(pub.calls) == before_calls
        assert plugin.dispatch("info", {})["last"]["verdict"] == "DROPPED"
    finally:
        plugin.stop()


def test_halt_is_idempotent_when_already_paused_and_start_blocks_on_release_failure():
    plugin, pub, _, _, clock, _ = _make_plugin(dry_run=False)
    try:
        plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=1, clock=clock))

        assert plugin.pause_for_explicit_command("loco.stop_move") is True
        holds_after_pause = plugin.dispatch("info", {})["holds"]
        calls_after_pause = len(pub.calls)

        # 已暂停且已归零后再次 halt 应幂等返回，不重复发零或累加 holds
        halt_res = plugin.halt()
        assert halt_res == {"state": "paused"}
        assert plugin.dispatch("info", {})["holds"] == holds_after_pause
        assert len(pub.calls) == calls_after_pause

        # 若 stop 期间发零失败，后续 start 在重试发零仍失败时必须拒绝启动
        assert plugin.dispatch("resume", {})["state"] == "running"
        clock.advance(0.05)
        plugin._on_message(_make_cmd([0.10, 0.0, 0.0, 0.0, 0.0, 0.0], seq=2, clock=clock))
        pub.fail_zero = True
        stop_err = plugin.dispatch("stop", {})
        assert stop_err["state"] == "error"
        assert stop_err["release_failed"] is True

        blocked_start = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert blocked_start["state"] == "error"
        assert blocked_start["release_failed"] is True

        # 恢复发布器后，start 自动重试发零确认并启动成功
        pub.fail_zero = False
        ok_start = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert ok_start["state"] == "running"
        assert plugin.motion_active() is False
    finally:
        pub.fail_zero = False
        plugin.stop()


def test_conflict_provider_blocks_start_and_resume_when_gait_or_dance_active():
    gait_busy = {"active": True}
    plugin, _, _, _, _, _ = _make_plugin(dry_run=True)
    plugin.register_conflict_provider(
        lambda: "gait 正在切换或稳定步态" if gait_busy["active"] else ""
    )
    try:
        err = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert err["state"] == "error"
        assert "gait" in err["message"]

        gait_busy["active"] = False
        assert plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        assert plugin.dispatch("pause", {})["state"] == "paused"

        gait_busy["active"] = True
        err2 = plugin.dispatch("resume", {})
        assert err2["state"] == "error"
        assert "gait" in err2["message"]
    finally:
        plugin.stop()


def test_conflict_provider_exception_fails_closed():
    plugin, _, _, _, _, _ = _make_plugin(dry_run=True)
    plugin.register_conflict_provider(lambda: (_ for _ in ()).throw(RuntimeError("probe boom")))
    err = plugin.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    assert err["state"] == "error"
    assert "fail-closed" in err["message"]


def test_bundle_dispatch_allows_loco_servo_config_and_pause_while_settling():
    import importlib.util

    fake_rclpy = types.ModuleType("rclpy")
    fake_exec = types.ModuleType("rclpy.executors")
    fake_ctx = types.ModuleType("rclpy.context")
    fake_exec.MultiThreadedExecutor = object
    fake_ctx.Context = object
    fake_rclpy.executors = fake_exec

    saved = {k: sys.modules.get(k) for k in ("rclpy", "rclpy.executors", "rclpy.context")}
    sys.modules["rclpy"] = fake_rclpy
    sys.modules["rclpy.executors"] = fake_exec
    sys.modules["rclpy.context"] = fake_ctx
    try:
        spec = importlib.util.spec_from_file_location("t800_main_behavior", T800_ROOT / "main.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v

    plugin, _, _, _, _, _ = _make_plugin(dry_run=True)

    class SettlingGroup:
        def blocking_outputs(self):
            return ["gait"]

    bundle = mod.T800DeviceBundle.__new__(mod.T800DeviceBundle)
    bundle._active_plugins = [plugin]
    bundle._motion_events = None
    bundle._motion_interrupt_group = SettlingGroup()

    assert "pause" not in bundle._SAFE_WHILE_MOTION_SETTLING
    assert "config" not in bundle._SAFE_WHILE_MOTION_SETTLING

    # settling 期间：loco_servo.config 与 pause 放行，resume 必须被拦截
    cfg_res = bundle.dispatch("loco_servo", {"action": "config", "rotate_only": True})
    assert cfg_res["ok"] is True
    assert cfg_res["rotate_only"] is True

    pause_res = bundle.dispatch("loco_servo", {"action": "pause"})
    assert pause_res["state"] == "idle"

    resume_res = bundle.dispatch("loco_servo", {"action": "resume"})
    assert "active or still settling" in resume_res["error"]


def test_t800_packaging_and_metadata_declare_loco_servo():
    cfg = yaml.safe_load((T800_ROOT / "config.yaml").read_text(encoding="utf-8"))
    servo_cfg = cfg["plugins"]["loco_servo"]
    assert servo_cfg["enabled"] is True
    assert servo_cfg["dry_run"] is True
    assert servo_cfg["require_standing"] is True
    assert servo_cfg["max_vyaw"] == 0.8
    assert "motion_state_timeout_sec" not in servo_cfg

    driver_meta = yaml.safe_load((T800_ROOT / "driver.yaml").read_text(encoding="utf-8"))
    card_names = {c["name"] for c in driver_meta["cards"]}
    assert "loco_servo" in card_names

    dockerfile = (T800_ROOT / "Dockerfile").read_text(encoding="utf-8")
    assert "loco_servo.py" in dockerfile
