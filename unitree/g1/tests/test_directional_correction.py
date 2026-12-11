"""Joint-limit-aware direction correction; physical geometry is checked by owner."""
import _point_test_helpers
import math

import pytest
import directional_kinematics as g


COMMAND = [1.0495992078930527,-.33165,-.09136783815360472,2.0944,-.11154916882514954]
BIAS = [-.06351319696013036,.026951085710525513,-.000994588067765978,
        -.05281526985168439,.0004793703556060791]
RIGHT = [.2926547825,-.2243207246,.0195942074,.9778409004,-.1476456523]
LEFT = [.28758546710014343,.23094800114631653,-.018096180632710457,
        .9727954864501953,.09320131689310074]


@pytest.fixture
def model():
    return g.DirectionalKinematics(dict(solver_mode='bounded_ik',verified_start_q_rad=RIGHT,
        ik_reference_q_rad=[-.268,-.096,.005,.041,1.5],angular_tolerance_deg=5))


def candidates(model, command, nominal, measured, target, **kwargs):
    return model.correction_candidates(command,nominal,measured,target,
        max_step_rad=kwargs.get('step',.06),max_total_rad=kwargs.get('total',.15))


def assert_bounds(model, values, command, nominal, measured, step=.06, total=.15):
    bias = [m-c for m,c in zip(measured,command)]
    assert len(values) <= 8
    for q in values:
        assert model._joint_angles(q)
        assert model._joint_angles([v+b for v,b in zip(q,bias)])
        assert max(abs(a-b) for a,b in zip(q,command)) <= step+1e-12
        assert max(abs(a-b) for a,b in zip(q,nominal)) <= total+1e-12
        assert q[4] == command[4]


def test_real_rearward_receipt_uses_shoulder_redundancy_without_exceeding_elbow_limit(model):
    measured = [c+b for c,b in zip(COMMAND,BIAS)]
    target = [-1.,0.,0.]
    assert model.evaluate(measured,target)['angular_error_deg'] == pytest.approx(6.73381218103)
    # The old joint-by-joint bias compensation requests 2.14721526985 rad.
    assert COMMAND[3]-BIAS[3] > model._chain[3].upper
    values = candidates(model,COMMAND,COMMAND,measured,target)
    assert values
    assert_bounds(model,values,COMMAND,COMMAND,measured)
    errors = [model.evaluate([q+b for q,b in zip(value,BIAS)],target)['angular_error_deg']
              for value in values]
    assert errors == sorted(errors)
    assert errors[0] < 5.
    assert values[0][3] <= 2.0944
    assert abs(values[0][0]-COMMAND[0]) > .01
    assert candidates(model,COMMAND,COMMAND,measured,target) == values


def test_rear_seam_uses_direction_vector_not_yaw_subtraction(model):
    measured = [c+b for c,b in zip(COMMAND,BIAS)]
    results = []
    for angle in (-180.,180.):
        yaw = math.radians(angle)
        target = [math.cos(yaw),math.sin(yaw),0.]
        values = candidates(model,COMMAND,COMMAND,measured,target)
        assert values
        results.append(model.evaluate([q+b for q,b in zip(values[0],BIAS)],target)['angular_error_deg'])
    assert results[0] == pytest.approx(results[1],abs=1e-10)


def test_pole_target_needs_no_defined_yaw(model):
    target = [0.,0.,1.]
    command = model.solve(target,RIGHT,left_q5=LEFT)
    measured = command[:]
    measured[0] -= .03
    values = candidates(model,command,command,measured,target)
    assert values
    assert_bounds(model,values,command,command,measured)
    bias = [m-c for m,c in zip(measured,command)]
    assert model.evaluate([v+b for v,b in zip(values[0],bias)],target)['angular_error_deg'] < 1.


@pytest.mark.parametrize('joint_index',range(4))
@pytest.mark.parametrize('bound',('lower','upper'))
def test_command_and_predicted_pose_respect_each_original_joint_boundary(model,joint_index,bound):
    command = [.2,-.4,.1,.2,.1]
    command[joint_index] = getattr(model._chain[joint_index],bound)
    measured = command[:]
    measured[joint_index] += .02 if bound == 'lower' else -.02
    target = model.direction(command)
    values = candidates(model,command,command,measured,target)
    assert_bounds(model,values,command,command,measured)
    bias = [m-c for m,c in zip(measured,command)]
    baseline = model.evaluate(measured,target)['angular_error_deg']
    assert all(model.evaluate([v+b for v,b in zip(q,bias)],target)['angular_error_deg'] < baseline-.01
               for q in values)


def test_total_offset_cap_is_not_reset_on_later_attempt(model):
    command = [.2,-.4,.1,.2,.1]
    nominal = [c-.145 for c in command[:4]]+[command[4]]
    measured = [c-.03 for c in command[:4]]+[command[4]]
    values = candidates(model,command,nominal,measured,model.direction(command))
    assert_bounds(model,values,command,nominal,measured)


def test_exact_direction_has_no_spurious_correction(model):
    assert candidates(model,RIGHT,RIGHT,RIGHT,model.direction(RIGHT)) == []


def test_disjoint_local_and_nominal_boxes_have_no_candidate(model):
    nominal = RIGHT[:]
    nominal[0] += .5
    assert candidates(model,RIGHT,nominal,RIGHT,model.direction(nominal)) == []


@pytest.mark.parametrize('step,total',((0.,.15),(.061,.15),(.06,.151),(True,.15),(float('nan'),.15)))
def test_correction_cannot_expand_budget_or_accept_invalid_bounds(model,step,total):
    with pytest.raises(ValueError):
        candidates(model,RIGHT,RIGHT,RIGHT,model.direction(RIGHT),step=step,total=total)
