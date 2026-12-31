"""Supervised, one-shot empty-gripper rehearsal. Never dispatched by the canvas."""
import argparse
import json
from pathlib import Path
import signal
import time

import numpy as np

from .box import rehearsal
from .kinematics import fk, tip
from .scene import Scene
from .wrist import load_profile


def validate_plan(plan, driver, profile):
    if (plan["state"] != "EMPTY_PREVIEW" or plan["arm"] != "right" or plan["can_interface"] != "can_a"
            or plan["serial"] != profile["serial"] or plan["calibration_id"] != profile["calibration_id"]
            or driver.can_name != "can_a" or plan["samples"] != 3):
        raise ValueError("WRONG_ARM_OR_OBSERVATION")
    if not 0 <= time.time() - int(plan["stamp_ns"]) / 1e9 <= 600:
        raise ValueError("BOX_PREVIEW_EXPIRED")
    state, grip = driver.get_state(), driver.get_gripper()
    path = np.asarray(plan["outbound_deg"], float)
    if (path.ndim != 2 or path.shape[1] != 6 or not 2 <= len(path) <= 12
            or not np.isfinite(path).all() or np.max(abs(path-path[0])) > 35
            or np.max(abs(np.diff(path, axis=0))) > 9.01
            or not np.allclose(path[0], state.joints_deg, atol=.3, rtol=0)):
        raise ValueError("INVALID_OR_CHANGED_START")
    width = plan["open_mm"]
    low, high = driver.gripper_range()
    if (not grip.enabled or grip.error_code or not abs(grip.width_mm-width) <= .5
            or not max(low, 10) <= plan["close_mm"] < width <= min(high, 70)):
        raise ValueError("INVALID_GRIPPER_START")
    scene = Scene("box", np.array(plan["center_mm"]), np.array(plan["size_mm"]),
                  np.radians(plan["yaw_deg"]), plan["table_z_mm"], np.empty((0, 6)))
    if (not np.isfinite(np.r_[scene.size, scene.center, scene.table_z, scene.yaw]).all()
            or not 10 <= scene.size[1] <= scene.size[0] <= 220 or not 16 < scene.size[2] < 200
            or abs(scene.table_z) > 100 or abs(scene.center[2]-scene.size[2]/2-scene.table_z) > .01):
        raise ValueError("INVALID_BOX")
    checked = rehearsal(scene, dict(joints_deg=path[0], joint_limits_deg=driver.joint_bounds_deg(),
                                    gripper={"width_mm": width}))
    # Recompute from geometry. Never forward a supplied waypoint list to the controller.
    route = checked["outbound_deg"]
    if (np.max(abs(np.asarray(checked["tcp_bounds_mm"])[:, :2] - scene.center[:2])) > 15
            or max(scene.size) > 60 or route.shape != path.shape
            or not np.allclose(route, path, atol=.01, rtol=0)
            or abs(checked["close_mm"] - plan["close_mm"]) > .01):
        raise ValueError("PATH_CHANGED")
    return checked


def repeat_check(driver, expected, width):
    from agilex.piper.control import ready_to_move

    state, grip = driver.get_state(), driver.get_gripper()
    ready_to_move(state)
    if (not np.allclose(state.joints_deg, expected, atol=.6, rtol=0)
            or not grip.enabled or grip.error_code or not abs(grip.width_mm-width) <= .7):
        raise RuntimeError("AIR_GRASP_TRACKING_ERROR")
    return state


def check_height(checked, measured_mm):
    error = abs(checked["start_pad_mm"] - measured_mm)
    if not np.isfinite(error) or error > 8 or checked["min_pad_mm"] - error < 35:
        raise ValueError("VERIFY_FINGERTIP_HEIGHT")


def execute(runtime, plan, profile, *, measured_mm, exit_teaching=False):
    from agilex.piper.intent_teaching import exit_teaching_and_hold

    runtime.require_motion_permission()
    with runtime.operation("piper_arm", "air_grasp"):
        driver = runtime.connected()
        checked = validate_plan(plan, driver, profile)
        check_height(checked, measured_mm)
        if not driver.stationary():
            raise RuntimeError("HOLD_WRIST_STILL")
        path = checked["outbound_deg"]
        width = checked["open_mm"]

        def permission():
            runtime.require_motion_permission()
            if runtime.cancel.is_set():
                raise RuntimeError("CANCELLED")

        permission()
        if exit_teaching:
            print("Mode", exit_teaching_and_hold(driver, require_permission=permission), flush=True)
        repeat_check(driver, path[0], width)
        # Each segment uses the existing fresh feedback, following error,
        # interpolation, cancellation and hold-on-error policy.
        def leg(points, label):
            for i, target in enumerate(points[1:]):
                permission()
                repeat_check(driver, points[i], width)
                driver._move_joint_target(target.tolist(), speed_deg_s=3., speed_pct=3)
                state = repeat_check(driver, target, width)
                actual = tip(*fk(np.radians(state.joints_deg)))
                print(label, i+1, "tcp_mm", actual.round(2), "joints_deg", state.joints_deg, flush=True)

        leg(path, "out")
        for opening in (checked["close_mm"], checked["open_mm"]):
            permission()
            repeat_check(driver, path[-1], width)
            try:
                feedback = driver.move_gripper(float(opening), torque=.2)
            except RuntimeError:
                # Preserve the driver failure. Never retry or retreat on an uncertain jaw.
                try:
                    actual = driver.get_gripper()
                    print("jaw_unconfirmed", "target_mm", opening, "actual_mm", actual.width_mm,
                          "effort_nm", actual.effort_nm, flush=True)
                except RuntimeError:
                    print("jaw_feedback_unavailable", flush=True)
                raise
            width = opening
            repeat_check(driver, path[-1], width)
            print("jaw_mm", feedback.width_mm, "effort_nm", feedback.effort_nm, flush=True)
        leg(path[::-1], "return")
        print("AIR_GRASP_COMPLETE", flush=True)


def main():
    import yaml
    from agilex.piper.runtime import PiperRuntime

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("preview", type=Path)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--measured-pad-mm", required=True, type=float)
    parser.add_argument("--exit-teaching", action="store_true")
    parser.add_argument("--confirm-empty-clear-supervised", action="store_true", required=True)
    args = parser.parse_args()
    config = yaml.safe_load((Path(__file__).parents[1] / "config.yaml").read_text())
    if config["grasp_anything"]["arm_interfaces"]["right"] != "can_a":
        raise ValueError("RIGHT_INTERFACE_MISMATCH")
    runtime = PiperRuntime(dict(config, can_interface="can_a"))
    plan = json.loads(args.preview.read_text())
    profile = load_profile(runtime.data_dir, "right", "can_a", args.serial)
    runtime.require_motion_permission()
    stamp = int(plan["stamp_ns"])
    marker = runtime.data_dir / f"air-{stamp}.used"
    with marker.open("x") as f:
        f.write(profile["calibration_id"])
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, lambda *_: runtime.request_stop())
    try:
        execute(runtime, plan, profile, measured_mm=args.measured_pad_mm,
                exit_teaching=args.exit_teaching)
    finally:
        runtime.stop()


if __name__ == "__main__":
    main()
