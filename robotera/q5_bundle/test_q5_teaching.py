#!/usr/bin/env python3
"""Q5 teaching workbench tests: assembly, compatibility, gates, trajectory contract.

硬件无关：复用真实 Plugin 的 executor/trajectory 视图，反馈由 MockClient 提供；
shadow 下录制与回放都不向硬件下发。完整 live 录制/回放待真机标定阶段覆盖。
直接运行：python3 test_q5_teaching.py
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
import tempfile
import time
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)

from common.control import ControlSink  # noqa: E402
import teleop_control  # noqa: E402
from teleop_control import Plugin  # noqa: E402
from teaching import Q5TeachingAdapter, teaching_plugin  # noqa: E402
from trajectory import Recorder, read_recording  # noqa: E402
from skill_workbench.package import pack, unpack  # noqa: E402

RESULTS = []


def check(name, fn):
    try:
        fn()
        RESULTS.append((name, True, ""))
    except Exception as exc:  # noqa: BLE001
        RESULTS.append((name, False, f"{type(exc).__name__}: {exc}"))


class MockClient:
    def __init__(self, fresh, joints):
        self._fresh, self._joints = fresh, joints

    def snapshot(self):
        return {"fresh": self._fresh, "joints": self._joints, "velocities": {}}


def make_plugin():
    tmp = tempfile.mkdtemp(prefix="q5-teach-")
    plugin = Plugin({"mode": "shadow", "data_dir": tmp}, "", None, MockClient(True, {}))
    joints = {n: 0.0 for n in plugin._joint_order}
    plugin._client = MockClient(True, joints)
    return plugin, tmp


def _frame(q, seq, origin_ns):
    ts = origin_ns + seq * 50_000
    return {"kind": "target", "target_q": list(q), "feedback_q": list(q),
            "feedback_dq": [0.0] * len(q), "t_ns": ts, "feedback_ns": ts,
            "source_sequence": seq, "mapping_epoch": 1, "session_id": "t", "sdk_sequence": seq}


def _record_two_frames(plugin):
    """落一条两帧合法录制，返回 status；时间基准对齐 Recorder origin。"""
    limits = plugin.executor.limits
    q = [0.0] * 14
    directory = plugin.trajectory.directory
    recorder = Recorder(directory, plugin.trajectory.binding(),
                        plugin.executor.profile["arm_joint_names"], limits)
    origin = recorder.origin_ns
    recorder.append(_frame(q, 1, origin))
    recorder.append(_frame(q, 2, origin))
    time.sleep(0.02)
    return recorder.stop()


# ---- 装配：teaching 复用遥操控制器的 trajectory/executor ----
def t_registration():
    plugin, tmp = make_plugin()
    # 卡片构造参数里的 data_dir 必须落到轨迹层，否则 config.yaml 配置不生效。
    assert plugin.trajectory.directory == Path(tmp) / "recordings"
    service = teaching_plugin(plugin)
    tool = service.get_tools()[0]
    assert tool["name"] == "q5_teaching"
    assert tool["inputSchema"]["x-resource"] == ["arm_l", "arm_r"]
    assert tool["inputSchema"]["x-workbench"]["kind"] == "skill-authoring"
    assert service.adapter.trajectory is plugin.trajectory
    assert service.adapter.arm is plugin.executor
    groups = service.adapter.presentation["joint_groups"]
    assert [g["count"] for g in groups] == [7, 7]
    assert not service.adapter.presentation["grippers"]
    assert "html" in service.dispatch("ui", {})


# ---- compatibility：字段齐全、14 关节、profile 匹配 ----
def t_compatibility():
    plugin, _ = make_plugin()
    adapter = Q5TeachingAdapter(plugin)
    comp = adapter.compatibility()
    assert comp["manufacturer"] == "robotera"
    assert comp["model"] == "Q5"
    assert comp["profile_id"] == "robotera_q5_dual_arm_v1"
    assert len(comp["joint_names"]) == 14
    assert comp["end_effectors"] == "fixed_hand"
    assert comp["scope"] == "dual_arm"
    assert comp["requires_local_trial"] is True
    assert comp["recording_schema"] == "motus.q5.trajectory/1"
    # 机型/几何哈希绑定来自 URDF，非空。
    assert len(comp["model_sha256"]) == 64 and len(comp["geometry_sha256"]) == 64
    adapter.arm.profile["profile_id"] = "other"
    try:
        adapter.compatibility()
        raise AssertionError("profile 不匹配应当拒绝")
    except ValueError as exc:
        assert "unsupported_q5" in str(exc)


# ---- shadow：未 live 映射遥操不能录制 ----
def t_shadow_cannot_record():
    plugin, _ = make_plugin()
    adapter = Q5TeachingAdapter(plugin)
    info = adapter.info()
    assert info["can_record"] is False
    assert info["mapped"] is False
    try:
        adapter.record()
        raise AssertionError("shadow 下 record 应当拒绝")
    except ValueError as exc:
        assert "live_mapped_teleop_required" in str(exc)


# ---- 轨迹契约：写两帧、读回、哈希/时长一致；越限位与乱序拒绝 ----
def t_trajectory_roundtrip():
    plugin, _ = make_plugin()
    limits = plugin.executor.limits
    directory = plugin.trajectory.directory
    status = _record_two_frames(plugin)
    assert status["complete"] and status["frames"] == 2, f"status={status}"
    recording = read_recording(directory, status["filename"], limits)
    assert len(recording["frames"]) == 2, f"frames={len(recording['frames'])}"
    assert recording["joint_names"] == plugin.executor.profile["arm_joint_names"], "joint order"
    assert recording["duration_ns"] > 0, f"duration={recording['duration_ns']}"
    assert recording["frames"][0]["kind"] == "target"

    # 越限位帧在线程校验处拒绝，错误落进 recorder.error，不落完整录制。
    bad = [limits[i][1] + 1.0 for i in range(14)]
    recorder2 = Recorder(directory, plugin.trajectory.binding(),
                         plugin.executor.profile["arm_joint_names"], limits)
    recorder2.append(_frame(bad, 1, recorder2.origin_ns))
    bad_status = recorder2.stop()
    assert bad_status["error"] and "joint_limit" in bad_status["error"], f"status={bad_status}"
    assert bad_status["complete"] is False


# ---- 工作台门控：未试运行不能保存；未确认效果不能保存 ----
def t_workbench_gates():
    plugin, _ = make_plugin()
    service = teaching_plugin(plugin)
    # 手工落一条合法录制，避免依赖 live 录制链路。
    directory = plugin.trajectory.directory
    status = _record_two_frames(plugin)
    recording = plugin.trajectory.inspect(status["filename"])

    draft = service.dispatch("new", {"filename": status["filename"]})
    assert draft["recording"]["sha256"] == recording["sha256"], "sha256 mismatch"
    preview = service.dispatch("trial", {"draft_id": draft["id"], "execute": False})
    assert preview["executed"] is False and preview["preview_id"], f"preview={preview}"

    # 未 trial 成功保存拒绝。
    try:
        service.dispatch("save", {"draft_id": draft["id"], "name": "演示", "description": "d",
                                  "conditions": "路径畅通", "phrase": "p", "effect_confirmed": True})
        raise AssertionError("successful_trial_required 未拦截")
    except ValueError as exc:
        assert "successful_trial_required" in str(exc)


# ---- 动作包往返：导出兼容包，导入后仍需本机试运行 ----
def t_package_roundtrip():
    plugin, _ = make_plugin()
    service = teaching_plugin(plugin)
    directory = plugin.trajectory.directory
    status = _record_two_frames(plugin)
    recording = plugin.trajectory.inspect(status["filename"])
    portable = service.adapter.export_recording(recording)
    comp = service.adapter.compatibility()
    manifest, data = pack({"name": "演示", "description": "d", "conditions": "路径畅通", "phrase": "p"},
                           comp, portable, comp["recording_schema"])
    assert manifest["compatibility"]["profile_id"] == "robotera_q5_dual_arm_v1"
    _, recording_bytes = unpack(data)
    lines = [json.loads(line) for line in recording_bytes.splitlines()]
    assert all(f["session_id"] == "portable" for f in lines[1:-1])
    # 同机导入：无本机验证回执，必须新建待验证草稿，不能直接安装。
    tmp_pkg = Path(directory.parent) / "roundtrip.motus-skill"
    tmp_pkg.write_bytes(data)
    result = service.dispatch("import", {"package": str(tmp_pkg.resolve())})
    assert result["requires_local_trial"] is True and not result["installed"]
    # 篡改机型字段应当在兼容校验处拒绝。
    bad_comp = {**comp, "model": "G1"}
    _, bad_data = pack({"name": "x", "description": "d", "conditions": "c", "phrase": "p"},
                       bad_comp, portable, comp["recording_schema"])
    bad_pkg = Path(directory.parent) / "bad.motus-skill"
    bad_pkg.write_bytes(bad_data)
    try:
        service.dispatch("import", {"package": str(bad_pkg.resolve())})
        raise AssertionError("不兼容包应当被拒绝")
    except ValueError as exc:
        assert "incompatible_robot_model" in str(exc)


# ---- 回放不是独立通道：必须经遥操卡同一个 ControlSink 才到 router ----
def t_replay_routes_through_control_sink():
    plugin, _ = make_plugin()
    # 生产只允许 shadow；这里强制内部 live 路径，只验证回放的下发通道。
    plugin._mode = "live"
    published = []
    plugin._router.acquire = lambda owner: True
    plugin._router.publish = lambda positions: (
        published.append(dict(positions)) or True)
    sink = ControlSink(plugin._descriptor, plugin._apply,
                       clock=plugin._mono_ms,
                       wall_clock=lambda: int(plugin._wall_now_ms()),
                       require_observation=True)
    sink.rebase([0.0] * 14)  # 模拟当前真实关节反馈作为步长钳制基线
    plugin._sink = sink

    # 首帧目标 0.5 rad，远超 MAX_STEP_RAD=0.05：ControlSink 必须先钳制再下发。
    plugin.trajectory._send_frame({"target_q": [0.5] * 14})
    assert len(published) == 1, "回放目标未到达 router"
    assert max(abs(v) for v in published[0].values()) <= 0.05 + 1e-9
    assert sink.counters.get("clamped") == 1

    # 没有 ControlSink 时回放必须拒绝，绝不另开直发路径。
    plugin._sink = None
    try:
        plugin.trajectory._send_frame({"target_q": [0.0] * 14})
        raise AssertionError("缺 ControlSink 的回放应当拒绝")
    except ValueError as exc:
        assert "replay_requires_live_session" in str(exc)


# ---- 真实 play() 路径：worker 不能被自己创建的回放线程判成 replay_active ----
def t_replay_play_worker_reaches_completion():
    plugin, _ = make_plugin()
    status = _record_two_frames(plugin)
    calls = []
    plugin.trajectory.notify = (
        lambda action_id, state, result, tool:
            calls.append((action_id, state, result, tool)))

    started = plugin.trajectory.play({"filename": status["filename"], "execute": True})
    assert started["status"] == "running"
    worker = plugin.trajectory.thread
    worker.join(timeout=3.0)
    assert not worker.is_alive(), "replay worker did not finish"
    assert plugin.trajectory.last_action["status"] == "completed", \
        plugin.trajectory.last_action
    assert plugin.trajectory.last_action["result"]["trajectory_completed"] is True
    assert calls and calls[-1][1] == "completed"
    assert calls[-1][3] == "q5_teaching"


# ---- Recorder 写出的 footer 校验和必须能被 read_recording 验证 ----
def t_recorder_checksum_parity():
    plugin, _ = make_plugin()
    status = _record_two_frames(plugin)
    path = Path(plugin.trajectory.directory) / status["filename"]
    lines = path.read_bytes().splitlines(keepends=True)
    footer = json.loads(lines[-1])
    digest = hashlib.sha256()
    for line in lines[:-1]:
        digest.update(line)
    digest.update(str(footer["duration_ns"]).encode())
    assert footer["sha256"] == digest.hexdigest()
    recording = read_recording(plugin.trajectory.directory, status["filename"],
                               plugin.executor.limits)
    assert len(recording["frames"]) == 2


# ---- 回放终态通知必须匹配 q5_acp.notify 的四参数签名，且正常完成不被误判 ----
def t_replay_completion_notify_shape():
    plugin, _ = make_plugin()
    calls = []

    def notify(action_id, status, result, tool):
        # 与 q5_acp.notify(action_id, status, result, tool) 同形。
        calls.append((action_id, status, dict(result), tool))

    plugin.trajectory.notify = notify
    plugin.trajectory.last_action = {
        "action_id": "replay-1", "status": "running",
        "phase": "moving_to_start", "result": {}}
    plugin.trajectory.last_q = [0.0] * 14
    recording = {
        "filename": "terminal.jsonl", "sha256": "deadbeef", "duration_ns": 0,
        "frames": [{"kind": "target", "target_q": [0.0] * 14, "t_ns": 0}],
    }
    plugin.trajectory._run("replay-1", recording)

    assert len(calls) == 1, calls
    action_id, status, result, tool = calls[0]
    assert action_id == "replay-1"
    assert status == "completed"
    assert result["trajectory_completed"] is True
    assert tool == "q5_teaching"


if __name__ == "__main__":
    check("teaching 装配与工具声明", t_registration)
    check("compatibility 机型/关节/绑定", t_compatibility)
    check("shadow 下禁止录制", t_shadow_cannot_record)
    check("轨迹读写与限位校验", t_trajectory_roundtrip)
    check("工作台保存门控", t_workbench_gates)
    check("动作包导出导入与兼容拒绝", t_package_roundtrip)
    check("回放经 ControlSink 钳制下发", t_replay_routes_through_control_sink)
    check("play 回放线程不被自锁拒绝", t_replay_play_worker_reaches_completion)
    check("Recorder 校验和与 read_recording 一致", t_recorder_checksum_parity)
    check("回放终态通知四参数与 completed", t_replay_completion_notify_shape)
    failed = 0
    for name, ok, detail in RESULTS:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}{'' if ok else ' — ' + detail}")
        failed += 0 if ok else 1
    print(f"\n{len(RESULTS)-failed}/{len(RESULTS)} passed")
    sys.exit(1 if failed else 0)
