"""Task-layer tests: IK trajectory, real-feedback closures and history recovery.

The fake arm servo/gripper in ``grasp_test_helpers`` stand in for hardware
commands; no test claims a physical robot result.  Tests explicitly assert that
the gripper feedback and task state are what make a grasp/lift pass or fail.
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parents[1])]

from grasp_executor import TaskError, time_parameterize_joint_path
from grasp_test_helpers import (
    FAST_MOTION,
    TASK_CONFIG,
    URDF_TEXT,
    build_stack,
    seed_measured_q16,
    target_from_seed,
)
from right_arm_model import RightArmModel


def _target_args(stage_width: float = 60.0) -> dict:
    x, y, z = target_from_seed(TASK_CONFIG)
    return {"x": x * 1000.0, "y": y * 1000.0, "z": z * 1000.0, "unit": "mm", "width_mm": stage_width}


def _live(task) -> dict:
    result = task.dispatch("mode", {"dry_run": False, "confirm": "LIVE"})
    assert result.get("state") == "ok", result
    return result


def _set_target(task, width: float = 60.0) -> None:
    args = _target_args(width)
    assert task.dispatch("set_target", {k: args[k] for k in ("x", "y", "z", "unit")})["state"] == "ok"
    assert task.dispatch("set_width", {"width_mm": width})["state"] == "ok"


def test_time_parameterization_is_continuous_bounded_and_time_monotone():
    q0 = [0.0] * 8
    q1 = [0.4, -0.2, 0.1, 0.0, -0.3, 0.0, 0.2, 0.0]
    path = [[*q0,], [*q1,]]
    plan = time_parameterize_joint_path(
        path, control_hz=50.0, max_speed_rad_s=0.25, max_accel_rad_s2=0.5, max_duration_s=20.0
    )
    assert plan.duration > 0.0
    assert plan.waypoints[0] == q0
    assert plan.waypoints[-1] == q1
    assert all(b > a for a, b in zip(plan.times, plan.times[1:]))
    assert plan.max_velocity_rad_s <= 0.25 + 1e-9
    assert plan.max_acceleration_rad_s2 <= 0.5 + 1e-9
    # No jumps: the largest adjacent joint delta times hz is below the speed cap.
    dt = 1.0 / 50.0
    for before, after in zip(plan.waypoints, plan.waypoints[1:]):
        assert max(abs(a - b) for a, b in zip(before, after)) <= 0.25 * dt + 1e-6


def test_time_parameterization_gives_up_rather_than_violating_limits():
    with pytest.raises(TaskError) as captured:
        time_parameterize_joint_path(
            [[0.0] * 8, [3.0] + [0.0] * 7],
            control_hz=50.0,
            max_speed_rad_s=0.01,
            max_accel_rad_s2=0.01,
            max_duration_s=0.5,
        )
    assert captured.value.code == "trajectory_too_long"


def test_preview_is_read_only_and_reports_three_planned_motions(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    _set_target(task)
    result = task.dispatch("preview")
    assert result["state"] == "ok", result
    assert result["frame"] == "base_link"
    x, y, z = target_from_seed(TASK_CONFIG)
    assert result["target_pose_xyzw_m"][:3] == pytest.approx([x, y, z], abs=1e-6)
    assert result["target_mm"] == pytest.approx([x * 1000.0, y * 1000.0, z * 1000.0], abs=1e-3)
    assert result["hardware_command_sent"] is False
    assert set(result["trajectories"]) == {"pregrasp", "approach", "lift_preview"}
    assert result["trajectories"]["pregrasp"]["duration_s"] > 0
    assert result["selected_plan"]["force_level"] == "medium"
    assert result["selected_plan"]["grasp_width_mm"] == 55.0
    assert result["gripper_plan"]["hardware_command_sent"] is False
    assert arm.submitted == []
    assert device.gripper.commands == []
    assert task._records == []


def test_preview_rejects_unreachable_target_without_issuing_hardware_commands(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    assert task.dispatch("set_target", {"x": 9000.0, "y": 9000.0, "z": 9000.0, "unit": "mm"})["state"] == "ok"
    assert task.dispatch("set_width", {"width_mm": 60.0})["state"] == "ok"
    result = task.dispatch("preview")
    assert result["state"] == "error"
    assert result["code"] in ("ik_unreachable", "workspace_violation", "ik_branch_jump")
    assert arm.submitted == [] and device.gripper.commands == []


def test_dry_run_pick_plans_all_stages_and_never_claims_success(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    args = _target_args()
    result = task.dispatch("pick", args)
    assert result["state"] == "dry_run"
    assert result["dry_run"] is True
    assert result["completed"] is False
    assert result["confirmed_held"] is False
    assert result["held"] is None
    assert result["hardware_command_sent"] is False
    assert result["hardware_motion"] is False
    assert set(result["steps"]) == {"pregrasp", "approach", "grasp", "lift_preview"}
    assert arm.submitted == []
    assert arm.start_calls == 0
    assert device.gripper.commands == []
    assert task._records == []


def test_live_pick_place_release_home_round_trip(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    initial = list(device._measured)
    _live(task)
    result = task.dispatch("pick", _target_args())
    assert result["state"] == "COMPLETED", result
    assert result["completed"] is True
    assert result["confirmed_held"] is True
    assert result["held"] is True
    assert result["hardware_command_sent"] is True
    assert len(result["steps"]) == 5
    assert [step["stage"] for step in result["steps"]] == [
        "pregrasp", "open", "approach", "grasp", "lift"
    ]
    assert result["post_lift_check"]["confirmed_held"] is True
    assert len(task._records) == 3
    assert [record["kind"] for record in task._records] == ["pregrasp", "approach", "lift"]
    assert all(record["classification"] == "COMPLETED" for record in task._records)
    assert arm.start_calls == 3
    assert arm.stop_calls == 3
    assert eef.is_holding("right") is True
    gripper_commands = len(device.gripper.commands)
    blocked_open = task.dispatch("open")
    assert blocked_open["state"] == "error"
    assert blocked_open["code"] == "grasp_holding"
    assert len(device.gripper.commands) == gripper_commands
    place = task.dispatch("place")
    assert place["state"] == "COMPLETED", place
    assert place["placed"] is True
    assert place["released"] is False
    assert eef.is_holding("right") is True
    assert len(task._records) == 2
    release = task.dispatch("release")
    assert release["state"] == "COMPLETED", release
    assert release["released"] is True
    assert eef.is_holding("right") is False
    home = task.dispatch("home")
    assert home["state"] == "COMPLETED", home
    assert home["remaining_records"] == 0
    assert home["holding_preserved"] is True
    assert len(task._records) == 0
    final = device.arm_joint_positions()
    assert final is not None
    # Home returns along the recorded joint paths to the measured initial pose.
    assert max(abs(a - b) for a, b in zip(final, initial)) < 0.03


def test_home_while_holding_never_opens_the_gripper(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    initial = list(device._measured)
    _live(task)
    result = task.dispatch("pick", _target_args())
    assert result["state"] == "COMPLETED"
    assert eef.is_holding("right") is True
    arms_before = arm.start_calls
    # A new supervised live CLI must be able to reconnect and explicitly
    # release; re-entering the already-live mode is a state-preserving no-op.
    reconnect = task.dispatch("mode", {"dry_run": False, "confirm": "LIVE"})
    assert reconnect["state"] == "ok" and reconnect.get("unchanged") is True
    assert eef.is_holding("right") is True
    assert task.dispatch("mode", {"dry_run": True})["code"] == "grasp_plan_committed"
    assert task.dispatch("pregrasp")["code"] == "grasp_holding"
    assert task.dispatch("pick", _target_args())["code"] == "grasp_holding"
    assert arm.start_calls == arms_before
    gripper_commands = list(device.gripper.commands)
    home = task.dispatch("home")
    assert home["state"] == "COMPLETED", home
    assert home["holding_preserved"] is True
    assert task._records == []
    assert eef.is_holding("right") is True
    # Home sends arm joint targets only; it never publishes a gripper command.
    assert device.gripper.commands == gripper_commands
    final = device.arm_joint_positions()
    assert max(abs(a - b) for a, b in zip(final, initial)) < 0.03


def test_empty_grasp_blocks_lift_and_is_not_a_success(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION, empty=True)
    _live(task)
    result = task.dispatch("pick", _target_args())
    assert result["state"] == "error"
    assert result["code"] == "grasp_not_confirmed"
    assert result["completed"] is False
    assert result["confirmed_held"] is False
    assert [record["kind"] for record in task._records] == ["pregrasp", "approach"]
    assert len(result["steps"]) == 4
    assert eef.is_holding("right") is False


def test_lift_is_refused_when_fresh_feedback_no_longer_confirms_hold(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    _live(task)
    _set_target(task)
    assert task.dispatch("pregrasp")["state"] == "COMPLETED"
    assert task.dispatch("open")["state"] == "COMPLETED"
    assert task.dispatch("approach")["state"] == "COMPLETED"
    assert task.dispatch("grasp")["state"] == "COMPLETED"
    assert eef.is_holding("right") is True
    # Simulate the object no longer blocking the fingers before the lift check.
    device.gripper.hold_enabled = False
    device.gripper.position = device.gripper.last_command
    before = len(arm.submitted)
    result = task.dispatch("lift", {"distance_mm": 100.0})
    assert result["state"] == "error"
    assert result["code"] == "grasp_not_confirmed"
    assert len(arm.submitted) == before
    assert not any(record["kind"] == "lift" for record in task._records)


def test_post_lift_slip_is_detected_without_automatic_release(tmp_path, monkeypatch):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    _live(task)
    _set_target(task)
    assert task.dispatch("pregrasp")["state"] == "COMPLETED"
    assert task.dispatch("open")["state"] == "COMPLETED"
    assert task.dispatch("approach")["state"] == "COMPLETED"
    assert task.dispatch("grasp")["state"] == "COMPLETED"
    original_check = task._check_grasp_result_locked
    calls = {"n": 0}

    def check_then_slip():
        calls["n"] += 1
        if calls["n"] >= 2:
            device.gripper.hold_enabled = False
            device.gripper.position = device.gripper.last_command
        return original_check()

    monkeypatch.setattr(task, "_check_grasp_result_locked", check_then_slip)
    commands_before_release = len(device.gripper.commands)
    result = task.dispatch("lift", {"distance_mm": 100.0})
    assert result["state"] == "error"
    assert result["code"] == "grasp_lost"
    assert result["confirmed_held"] is False
    assert "diagnostic" in result
    # A lift motion was actually executed and recorded, but no release was sent.
    assert any(record["kind"] == "lift" for record in task._records)
    assert len(device.gripper.commands) == commands_before_release
    assert eef.is_holding("right") is False


def test_stop_is_processed_while_pick_holds_the_action_lock(tmp_path):
    slow = {
        "control_hz": 50.0,
        "max_joint_speed_rad_s": 0.17,
        "max_joint_accel_rad_s2": 0.45,
        "settle_hold_s": 0.4,
        "stall_time_s": 2.0,
        "stall_grace_s": 0.8,
    }
    task, device, arm, eef = build_stack(tmp_path, motion=slow)
    _live(task)
    result_box = {}

    def run_pick():
        result_box["result"] = task.dispatch("pick", _target_args())

    worker = threading.Thread(target=run_pick)
    worker.start()
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not task.is_moving():
        time.sleep(0.01)
    assert task.is_moving()
    started = time.monotonic()
    stop_result = task.dispatch("stop")
    elapsed = time.monotonic() - started
    assert elapsed < 1.0
    assert stop_result["state"] == "STOPPED"
    assert stop_result["stop_requested"] is True
    worker.join(timeout=10.0)
    assert not worker.is_alive()
    result = result_box["result"]
    assert result["state"] == "error"
    assert result["code"] == "pregrasp_incomplete"
    assert result["steps"][0]["result"]["state"] == "STOPPED"
    assert result["history_records"] >= 1
    assert all(record["kind"] != "lift" for record in task._records)
    assert device.gripper.commands == []
    # The interrupted motion is recorded only up to the submitted setpoints.
    assert len(task._records[0]["commands"]) < 1000


def test_feedback_loss_is_a_fault_not_a_false_completion(tmp_path):
    task, device, arm, eef = build_stack(
        tmp_path,
        motion={**FAST_MOTION, "max_joint_speed_rad_s": 0.25, "max_joint_accel_rad_s2": 0.6},
    )
    _live(task)
    result_box = {}

    def run_pick():
        result_box["result"] = task.dispatch("pick", _target_args())

    worker = threading.Thread(target=run_pick)
    worker.start()
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not task.is_moving():
        time.sleep(0.002)
    assert task.is_moving()
    device.fail_feedback = True
    worker.join(timeout=10.0)
    assert not worker.is_alive()
    result = result_box["result"]
    assert result["state"] == "error"
    assert result["code"] == "pregrasp_incomplete"
    motion = result["steps"][0]["result"]
    assert motion["state"] == "FAULT"
    assert motion["fault"]["reason"] == "joint feedback stale or unavailable"
    assert "diagnostic" in motion
    assert motion["hardware_command_sent"] is True
    assert not any(record["kind"] == "lift" for record in task._records)


def test_few_degrees_of_steady_error_and_small_jitter_do_not_abort(tmp_path):
    task, device, arm, eef = build_stack(
        tmp_path,
        motion=FAST_MOTION,
        stage={name: {"pos_m": 0.05, "rot_rad": 0.20} for name in ("pregrasp", "approach", "lift")},
    )
    arm.error_vector = [0.0] * 7 + [0.02]   # ~1.15 degrees persistent steady error
    device.jitter_rad = 0.001               # ~0.06 degrees feedback jitter
    _live(task)
    result = task.dispatch("pick", _target_args())
    assert result["state"] == "COMPLETED", result
    assert result["confirmed_held"] is True
    assert all(step["result"].get("state") != "FAULT" for step in result["steps"])


def test_motor_lag_and_settle_window_are_tolerated(tmp_path):
    task, device, arm, eef = build_stack(
        tmp_path,
        motion={
            **FAST_MOTION,
            "settle_hold_s": 0.30,
            "feedback_loss_grace_s": 0.10,
            "stall_time_s": 0.50,
            "stall_grace_s": 0.10,
        },
    )
    arm.lag_alpha = 0.65
    arm.deadband_rad = 0.008  # ~0.46 degrees: small commands are not instant
    _live(task)
    result = task.dispatch("pick", _target_args())
    assert result["state"] == "COMPLETED", result
    assert result["confirmed_held"] is True
    motion_steps = [step["result"] for step in result["steps"] if step["stage"] in ("pregrasp", "approach", "lift")]
    assert len(motion_steps) == 3
    assert all(step["state"] == "COMPLETED" for step in motion_steps)


def test_control_owner_conflict_blocks_motion_before_any_arm_command(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    _live(task)
    _set_target(task)
    device._teleop_active = True
    result = task.dispatch("pregrasp")
    assert result["state"] == "error"
    assert result["code"] == "controller_owner_conflict"
    assert arm.submitted == []
    assert device.gripper.commands == []


def test_live_mode_requires_explicit_confirmation_and_leaves_dry_run_intact(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    result = task.dispatch("mode", {"dry_run": False})
    assert result["state"] == "error"
    assert result["code"] == "confirmation_required"
    assert task._dry_run is True
    assert arm._dry_run is True
    assert eef._dry_run is True
    result = task.dispatch("mode", {"dry_run": False, "confirm": "not-live"})
    assert result["code"] == "confirmation_required"
    assert arm.start_calls == 0 and device.gripper.commands == []


def test_live_mode_refuses_task_speed_above_servo_cap(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    arm.arm_speed = 0.3491
    arm.max_accel_rad_s2 = 3.0
    result = task.dispatch("mode", {"dry_run": False, "confirm": "LIVE"})
    assert result["state"] == "error"
    assert result["code"] == "speed_config_conflict"
    assert task._dry_run is True
    assert arm._dry_run is True and eef._dry_run is True


def test_workspace_and_joint_limits_are_checked_before_motion(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    model = RightArmModel(URDF_TEXT, body_lift_m=0.60)
    q = seed_measured_q16(TASK_CONFIG)[8:16]
    task._validate_workspace(model, q, index=0, label="test")
    task._workspace_cfg["x_min_m"] = 1.0
    with pytest.raises(TaskError) as captured:
        task._validate_workspace(model, q, index=0, label="test")
    assert captured.value.code == "workspace_violation"
    bad = list(q)
    bad[1] = model.upper[1] + 0.2
    with pytest.raises(TaskError) as captured:
        task._validate_joint_limits(model, bad, index=1, label="test")
    assert captured.value.code == "joint_limit"
    assert arm.submitted == [] and device.gripper.commands == []


def test_right_arm_motion_holds_real_left_arm_pose_instead_of_zero_filling(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    left_hold = [0.05, -0.08, 0.03, 0.12, -0.10, 0.04, -0.03, 0.06]
    device._measured[:8] = list(left_hold)
    _live(task)
    _set_target(task)
    assert task.dispatch("pregrasp")["state"] == "COMPLETED"
    assert arm.submitted
    assert all(command[:8] == left_hold for command in arm.submitted)
    assert any(command[8:] != [0.0] * 8 for command in arm.submitted)


def test_undo_reverses_the_last_arm_motion_and_preserves_gripper_state(tmp_path):
    task, device, arm, eef = build_stack(tmp_path, motion=FAST_MOTION)
    _live(task)
    _set_target(task)
    assert task.dispatch("pregrasp")["state"] == "COMPLETED"
    assert len(task._records) == 1
    gripper_commands_before = list(device.gripper.commands)
    result = task.dispatch("undo")
    assert result["state"] == "COMPLETED", result
    assert len(task._records) == 0
    assert device.gripper.commands == gripper_commands_before
    final = device.arm_joint_positions()
    initial = seed_measured_q16(TASK_CONFIG)
    assert max(abs(a - b) for a, b in zip(final, initial)) < 0.03
