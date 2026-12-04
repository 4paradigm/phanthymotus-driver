"""Measured geometry diagnostics preserve the existing rejection predicate."""
import _point_test_helpers
import json
import math

import pytest
import directional_kinematics as g


RIGHT = [.2926547825,-.2243207246,.0195942074,.9778409004,-.1476456523]
LEFT = [.28758546710014343,.23094800114631653,-.018096180632710457,
        .9727954864501953,.09320131689310074]
CYLINDER_HIT = [.270413737,-.204308744,.032104068,.958488028,-.167813439]
TORSO_HIT = [.8107739120388371,.7623241339676796,.10716079911533472,
             .5597023325528259,-.41994657152791204]


@pytest.fixture
def model():
    return g.DirectionalKinematics(dict(solver_mode='bounded_ik',verified_start_q_rad=RIGHT,
        ik_reference_q_rad=[-.268,-.096,.005,.041,1.5],angular_tolerance_deg=5))


@pytest.mark.parametrize('kind',('lower_body_cylinder','body_box','left_arm_box'))
def test_geometry_evidence_matches_original_distance_and_limiting_right_box(model,kind):
    left = LEFT
    if kind == 'lower_body_cylinder':
        q = CYLINDER_HIT
    elif kind == 'body_box':
        q = TORSO_HIT
    else:
        q = model.solve([0,1,0],RIGHT,left_q5=LEFT)
        left = [q[0],-q[1],-q[2],q[3],-q[4]]
    old_clearance,old_box = model._clearance_with_box(q,left_bounds=model._left_obstacles(left))
    assert old_clearance < .003
    with pytest.raises(ValueError,match='^directional_measured_body_clearance$') as caught:
        model.check_measured_pose(q,left_q5=left)
    assert isinstance(caught.value,g.DirectionalGeometryError)
    evidence = caught.value.geometry_failure
    assert evidence['predicate'] == 'measured_body_clearance'
    assert evidence['frame'] == 'torso_link'
    assert evidence['clearance_m'] == old_clearance
    assert evidence['min_clearance_m'] == .003
    assert (evidence['right_link_index'],evidence['right_box_index']) == old_box
    assert evidence['obstacle_kind'] == kind
    x,y,z,X,Y,Z = evidence['right_bounds_m']
    assert x <= X and y <= Y and z <= Z
    if kind == 'lower_body_cylinder':
        assert evidence['cylinder'] == {'radius_m':.18,'z_max_m':-.115}
        distance = math.hypot(max(0.,math.hypot(max(0.,x,-X),max(0.,y,-Y))-.18),max(0.,z+.115))
    else:
        l,b,d,r,t,u = evidence['obstacle_bounds_m']
        distance = math.hypot(max(0.,l-X,x-r),max(0.,b-Y,y-t),max(0.,d-Z,z-u))
        if kind == 'body_box':
            assert evidence['obstacle_bounds_m'] == list(g._BODY_BOXES[evidence['body_box_index']])
        else:
            assert evidence['obstacle_bounds_m'] == list(model._left_obstacles(left)[evidence['left_flat_box_index']])
            assert evidence['left_link'].startswith('left_')
    assert distance == evidence['clearance_m']
    json.dumps(evidence,allow_nan=False)


def test_passing_measured_sample_does_not_compute_evidence_or_second_geometry_pass(model,monkeypatch):
    original = model._collision_bounds
    calls = []
    def bounds(*args,**kwargs):
        calls.append(1)
        yield from original(*args,**kwargs)
    monkeypatch.setattr(model,'_collision_bounds',bounds)
    monkeypatch.setattr(model,'_measured_clearance_evidence',lambda *args:pytest.fail('passing sample computed failure evidence'))
    assert model.check_measured_pose(RIGHT,left_q5=LEFT) >= .003
    assert len(calls) == 1


def test_rejected_sample_adds_only_one_failure_specific_geometry_pass(model,monkeypatch):
    original = model._collision_bounds
    calls = []
    def bounds(*args,**kwargs):
        calls.append(1)
        yield from original(*args,**kwargs)
    monkeypatch.setattr(model,'_collision_bounds',bounds)
    with pytest.raises(g.DirectionalGeometryError):
        model.check_measured_pose(CYLINDER_HIT,left_q5=LEFT)
    assert len(calls) == 2


def test_joint_limit_and_missing_left_failures_are_not_relabelled_geometry(model):
    q = RIGHT[:]
    q[0] = model._chain[0].upper+.01
    with pytest.raises(ValueError,match='directional_joint_limit') as caught:
        model.check_measured_pose(q,left_q5=LEFT)
    assert not hasattr(caught.value,'geometry_failure')
    with pytest.raises(ValueError,match='directional_left_feedback_required') as caught:
        model.check_measured_pose(RIGHT)
    assert not hasattr(caught.value,'geometry_failure')
