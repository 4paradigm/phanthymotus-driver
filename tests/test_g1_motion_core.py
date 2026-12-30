"""Fixed-hand G1_23 planning and gravity regression, without hardware."""
import threading
from unittest.mock import Mock

import numpy as np
import pytest

from test_g1_arm_servo import servo, setup_card, start_and_confirm
from motion.arm_paths import READY, request


def test_g1_model_keeps_body_geometry_and_all_collision_pairs():
    card, _ = setup_card()
    p = card.motion.planner
    assert len(p.model.checker.pairs) == 1076
    # Measured against the former fixed-hand model. Do not silently drop
    # the foot/shoulder primitives, hand extensions, or parked contacts.
    assert p.clearance(READY, {}) == pytest.approx(.03256283332066, abs=1e-8)
    assert p.clearance(np.zeros(10), {}) == pytest.approx(-.01596150380022, abs=1e-8)
    tips = p.pose(READY, {})
    np.testing.assert_allclose(p.pose(READY, {"waist_yaw_joint": .42}), tips, atol=1e-9)
    reaches = np.linalg.norm(tips - p.pose(READY, {}, wrists=True), axis=1)
    np.testing.assert_allclose(reaches, .10798, atol=.0001)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 5.001, -5.001])
def test_bad_gravity_prevents_takeover_and_cannot_leak_into_a_stream(monkeypatch, bad):
    card, _ = setup_card()
    sdk = Mock(weight=0.)
    factory = Mock(return_value=sdk)
    monkeypatch.setattr(servo, "ArmSdkChannel", factory)
    monkeypatch.setattr(servo.time, "sleep", lambda _: None)
    monkeypatch.setattr(servo, "GravityCompensation", lambda *_: lambda q: [bad] * 10)
    assert card.dispatch("config", {"enable_motion": True})["dry_run"]
    assert card.dispatch("start", {})["dry_run"]
    assert card.dispatch("confirm_takeover", {})["state"] == "error"
    assert card.dry and card.gravity is None and not card.occupies_arms()
    factory.assert_not_called()
    card.dispatch("stop", {})
    assert start_and_confirm(card)["owns_arms"]
    assert card.gravity is None and sdk.publish_servo_position.called
    sdk.publish_stream.assert_not_called()
    card.dispatch("stop", {})


def test_fixed_hand_static_shoulder_load_preserves_arrival_threshold():
    # The measured 20 cm endpoint on 34a7798c was 1.07005 rad. Evaluate
    # an independent full-body gravity model at the *actual* angle.
    import pinocchio as pin

    card, motors = setup_card()
    for i, q in zip(card.ids, READY):
        motors[i].q = float(q)
    planner = card.motion.planner
    plan = planner.plan(READY, READY, {}, request("draw", dict(size_cm=20, laps=2)), threading.Event())
    target = plan.samples[-1]
    gravity = card._new_gravity()
    tau = np.asarray(gravity(target))
    assert 2.9 < tau[1] < 3.6
    model = pin.buildModelFromXML(card.xml)
    data = model.createData()
    indices = [model.joints[model.getJointId(n)].idx_q for n in card.desc.joint_names]
    kp = np.array([80., 80., 80., 80., 40.] * 2)

    def error(ff, scale):
        q = pin.neutral(model)
        q[indices] = target
        for _ in range(10):
            load = pin.computeGeneralizedGravity(model, data, q)[indices]
            q[indices] = target - (scale * load - ff) / kp
        return abs(q[indices] - target)

    # Synthetic effective load variation only. No measured offset or scale
    # factor is used to command the robot.
    assert error(0., 1.4)[1] > .05
    assert max(error(tau, 1.4)) < .03
    assert max(error(tau, 2.)) > .03
    np.testing.assert_allclose(error(tau, 1.), np.zeros(10), atol=1e-8)
