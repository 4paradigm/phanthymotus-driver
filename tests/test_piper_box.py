"""Synthetic wrist data and a no-hardware driver for PiPER box rehearsal."""
import contextlib
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from agilex.piper.grasp_anything import air_grasp, box
from agilex.piper.grasp_anything.handeye import base_link6
from agilex.piper.grasp_anything.kinematics import HIGH, LOW


@pytest.fixture
def sample():
    q = [1.63, 72., -42.38, 0., 60., -2.78]
    arm = dict(joints_deg=q, joint_limits_deg=np.degrees(np.column_stack((LOW, HIGH))),
               gripper={"width_mm": 66.6})
    camera = np.array([[1., 0, 0, 206], [0, -1, 0, 6], [0, 0, -1, 244], [0, 0, 0, 1]])
    profile = dict(serial="test", calibration_id="one",
                   link6_from_camera=np.linalg.inv(base_link6(q)) @ camera)
    depth = np.full((480, 640), 250, np.uint16)
    depth[218:262, 277:363] = 231

    def acquire():
        return dict(depth_mm=depth, stamp_ns=time.time_ns(),
                    K=np.array([[500., 0, 320], [0, 500., 240], [0, 0, 1]])), arm, profile
    return acquire


def test_detect(sample):
    scene = box.detect(*sample())
    np.testing.assert_allclose(scene.size, [40, 20, 19], atol=1)
    np.testing.assert_allclose(scene.center, [206, 6, 3.5], atol=.5)
    d = sample()[0]["depth_mm"]
    d[130:170, 277:363] = 231
    with pytest.raises(ValueError, match="AMBIGUOUS"):
        box.detect(*sample())
    d.fill(0)
    with pytest.raises(ValueError, match="INSUFFICIENT"):
        box.detect(*sample())


def test_unsafe_frames(sample):
    frame = sample()
    with pytest.raises(ValueError, match="UNSTABLE"):
        box.preview(lambda: frame)
    ref = box.preview(sample)
    assert ref["state"] == "BOX_PREVIEW"
    with pytest.raises(ValueError, match="EMPTY_TABLE"):
        box.empty_preview(sample, ref)
    d = frame[0]["depth_mm"]
    d.fill(250)
    d[210:270, 280:350] = 0
    with pytest.raises(ValueError, match="EMPTY_TABLE"):
        box.empty_preview(sample, ref)


def test_rehearsal(sample):
    ref = box.preview(sample)
    pair, arm, profile = sample()
    pair["depth_mm"].fill(250)
    plan = dict(box.empty_preview(sample, ref), arm="right", can_interface="can_a")
    assert 41 < plan["min_pad_mm"] < 44
    assert plan["hover_mm"][2] > plan["grasp"]["tcp_mm"][2] + 30
    state = NS(joints_deg=arm["joints_deg"], control_mode="CAN_CTRL", arm_status="NORMAL",
               enabled=[True]*6, teach_status="DISABLED", error_code=0, motor_faults=[])
    grip = NS(width_mm=66.6, enabled=True, error_code=0, effort_nm=0.)
    moves, jaws = [], []

    def move(target, **kwargs):
        assert kwargs == dict(speed_deg_s=3., speed_pct=3)
        moves.append(target)
        state.joints_deg = target

    def jaw(width, torque):
        assert torque == .2
        jaws.append(width)
        grip.width_mm = width
        return grip

    driver = NS(can_name="can_a", get_state=lambda: state, get_gripper=lambda: grip,
                stationary=lambda: True, gripper_range=lambda: (0, 70),
                joint_bounds_deg=lambda: arm["joint_limits_deg"],
                _move_joint_target=move, move_gripper=jaw)
    runtime = NS(connected=lambda: driver, operation=lambda *a: contextlib.nullcontext(),
                 require_motion_permission=lambda: None, cancel=threading.Event())
    for bad in (dict(arm="left"), dict(stamp_ns="0"), dict(state="BOX_PREVIEW"),
                dict(outbound_deg=plan["outbound_deg"] + .1)):
        with pytest.raises(ValueError):
            air_grasp.validate_plan(dict(plan, **bad), driver, profile)
    height = plan["start_pad_mm"]
    with pytest.raises(ValueError, match="HEIGHT"):
        air_grasp.execute(runtime, plan, profile, measured_mm=height - 25)
    runtime.cancel.set()
    with pytest.raises(RuntimeError, match="CANCELLED"):
        air_grasp.execute(runtime, plan, profile, measured_mm=height)
    assert not jaws and not moves
    runtime.cancel.clear()
    air_grasp.execute(runtime, plan, profile, measured_mm=height)
    np.testing.assert_allclose(jaws, [plan["close_mm"], 66.6])
    path = plan["outbound_deg"]
    np.testing.assert_allclose(moves, np.vstack([path[1:], path[-2::-1]]))

    def incomplete_reopen(width, torque):
        if width == 66.6:
            grip.width_mm = 65.6
            raise RuntimeError("gripper timeout")
        return jaw(width, torque)

    moves.clear()
    driver.move_gripper = incomplete_reopen
    with pytest.raises(RuntimeError, match="gripper timeout"):
        air_grasp.execute(runtime, plan, profile, measured_mm=height)
    np.testing.assert_allclose(moves, path[1:])
    assert grip.width_mm == 65.6
