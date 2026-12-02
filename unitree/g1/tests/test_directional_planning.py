"""Finite route planning, not physical execution or external angle accuracy."""
import _point_test_helpers
import math

import pytest
import directional_kinematics as g


RIGHT = [.2926547825,-.2243207246,.0195942074,.9778409004,-.1476456523]
LEFT = [.28758546710014343,.23094800114631653,-.018096180632710457,
        .9727954864501953,.09320131689310074]
DENSE_WITNESS = [-.6091819430071247,-.5116359374999999,.8039215987796208,
                 .08181249999999984,-.1476456523]


@pytest.fixture
def model():
    return g.DirectionalKinematics(dict(solver_mode='bounded_ik',verified_start_q_rad=RIGHT,
        ik_reference_q_rad=[-.268,-.096,.005,.041,1.5],angular_tolerance_deg=5))


def direction(yaw,pitch):
    y,p = map(math.radians,(yaw,pitch))
    return [math.cos(y)*math.cos(p),math.sin(y)*math.cos(p),math.sin(p)]


def test_direct_request_preserves_single_segment_and_solve_compatibility(model):
    target = direction(20,20)
    plan = model.plan(target,RIGHT,left_q5=LEFT)
    assert plan['search_diagnostics']['status'] == 'direct'
    assert plan['waypoints_q_rad'] == [RIGHT,plan['target_q_rad']]
    assert model.solve(target,RIGHT,left_q5=LEFT) == plan['target_q_rad']
    assert model.plan_path(RIGHT,plan['target_q_rad'],left_q5=LEFT) == plan['waypoints_q_rad']


def test_left_down_request_uses_certified_detour_instead_of_unreachable(model):
    target = direction(90,-60)
    plan = model.plan(target,RIGHT,left_q5=LEFT)
    route = plan['waypoints_q_rad']
    assert route[0] == RIGHT and route[-1] == plan['target_q_rad']
    assert len(route) == 3
    assert plan['search_diagnostics']['status'] == 'waypoint'
    assert 0 < plan['search_diagnostics']['certificate_nodes_used'] <= 4095
    assert g.angular_error_deg(model.direction(route[-1]),target) < .01
    with pytest.raises(ValueError,match='directional_body_clearance'):
        model.check_path(route[0],route[-1],left_q5=LEFT)
    for a,b in zip(route,route[1:]):
        assert model.check_path(a,b,left_q5=LEFT) >= .003
        assert model.check_path(b,a,left_q5=LEFT) >= .003
    assert model.plan(target,RIGHT,left_q5=LEFT) == plan


def test_plan_path_replans_route_to_exact_endpoint(model):
    target = model.plan(direction(90,-60),RIGHT,left_q5=LEFT)['target_q_rad']
    route = model.plan_path(RIGHT,target,left_q5=LEFT)
    assert route[0] == RIGHT and route[-1] == target and len(route) == 3
    for a,b in zip(route,route[1:]):
        assert model.check_path(a,b,left_q5=LEFT) >= .003


def test_adaptive_search_reaches_dense_solution_without_relaxing_certificate(model,monkeypatch):
    # At +45° horizontal the witness uses roll and elbow seeds unique to
    # the 64-division grid, and its nominal path retains at least 6 mm.
    # Isolate grid expansion policy while retaining the real path certificate.
    calls = []
    def candidates(target,start,*,left_bounds=None,divisions=8):
        calls.append(divisions)
        return [tuple(DENSE_WITNESS)] if divisions == 64 else []
    monkeypatch.setattr(model,'_direction_candidates',candidates)
    target = direction(45,0)
    plan = model.plan(target,RIGHT,left_q5=LEFT)
    assert calls == [8,16,32,64]
    assert plan['search_diagnostics']['grid_divisions'] == calls
    assert plan['search_diagnostics']['status'] == 'direct'
    assert plan['target_q_rad'] == DENSE_WITNESS
    assert g.angular_error_deg(model.direction(DENSE_WITNESS),target) < .01
    assert model.check_path(RIGHT,DENSE_WITNESS,left_q5=LEFT) >= .006


def test_candidate_33_is_not_discarded_while_certificate_budget_remains(model,monkeypatch):
    # Isolate candidate scheduling: the old [:32] silently discarded this path.
    candidates = [tuple([RIGHT[0]+i*.0001]+RIGHT[1:]) for i in range(40)]
    monkeypatch.setattr(model,'_direction_candidates',lambda *a,**k: candidates)
    attempted = []
    def certificate(start,target,*,left_q5=None,_node_budget=None):
        assert _node_budget[0] > 0
        _node_budget[0] -= 1
        attempted.append(target)
        if len(attempted) < 33:
            raise ValueError('directional_body_clearance')
        return .004
    monkeypatch.setattr(model,'check_path',certificate)
    plan = model.plan(direction(20,20),RIGHT,left_q5=LEFT)
    assert len(attempted) == 33
    assert plan['target_q_rad'] == list(candidates[32])
    assert plan['search_diagnostics']['certificate_nodes_used'] == 33


@pytest.mark.parametrize('method',('plan','plan_path'))
def test_zero_budget_has_distinct_failure_and_no_unchecked_route(model,monkeypatch,method):
    monkeypatch.setattr(g,'_MAX_IK_TOTAL_CERTIFICATE_NODES',0)
    with pytest.raises(g.DirectionalPlanningError,match='directional_geometry_budget_exceeded') as caught:
        if method == 'plan': model.plan(direction(20,20),RIGHT,left_q5=LEFT)
        else: model.plan_path(RIGHT,RIGHT,left_q5=LEFT)
    assert caught.value.search_diagnostics['status'] == 'budget_exhausted'
    assert caught.value.search_diagnostics['certificate_nodes_used'] == 0


def test_direct_and_detour_checks_share_one_total_budget(model,monkeypatch):
    monkeypatch.setattr(g,'_MAX_IK_TOTAL_CERTIFICATE_NODES',5)
    seen_budgets = []
    def reject(start,target,*,left_q5=None,_node_budget=None):
        seen_budgets.append(_node_budget)
        assert _node_budget[0] > 0
        _node_budget[0] -= 1
        raise ValueError('directional_body_clearance')
    monkeypatch.setattr(model,'check_path',reject)
    with pytest.raises(g.DirectionalPlanningError,match='directional_geometry_budget_exceeded') as caught:
        model.plan(direction(90,-60),RIGHT,left_q5=LEFT)
    assert len(seen_budgets) == 5
    assert all(item is seen_budgets[0] for item in seen_budgets)
    assert caught.value.search_diagnostics['certificate_nodes_used'] == 5


def test_no_ik_candidate_reports_finite_search_not_certificate_failure(model,monkeypatch):
    monkeypatch.setattr(model,'_direction_candidates',lambda *a,**k: [])
    with pytest.raises(g.DirectionalPlanningError,match='directional_no_feasible_solution') as caught:
        model.plan(direction(90,-60),RIGHT,left_q5=LEFT)
    evidence = caught.value.search_diagnostics
    assert evidence['status'] == 'finite_ik_search_exhausted'
    assert evidence['grid_divisions'] == [8,16,32,64]
    assert evidence['certificate_nodes_used'] == 0


def test_route_search_does_not_bypass_original_joint_limits_or_left_feedback(model):
    invalid = RIGHT[:]
    invalid[1] = model._chain[1].upper+.001
    with pytest.raises(ValueError,match='directional_joint_limit'):
        model.plan_path(RIGHT,invalid,left_q5=LEFT)
    with pytest.raises(ValueError,match='directional_left_feedback_required'):
        model.plan_path(RIGHT,RIGHT)


# Rounded G1_23 field feedback for +45° yaw, horizontal. Angles are radians.
APPROACH_START = [.289527, -.220162, .012811, .977781, -.111669]
APPROACH_LEFT = [.286519, .223674, -.016778, .973191, .140731]
NARROW_ENDPOINT = [-.564887, -.4, .784440, .130900, -.111717]


def test_horizontal_left_point_selects_route_with_planning_clearance(model):
    target = direction(45, 0)
    assert g.angular_error_deg(model.direction(NARROW_ENDPOINT), target) < .01
    with pytest.raises(ValueError, match='directional_body_clearance'):
        model.check_path(APPROACH_START, NARROW_ENDPOINT, left_q5=APPROACH_LEFT)

    plan = model.plan(target, APPROACH_START, left_q5=APPROACH_LEFT)
    route = plan['waypoints_q_rad']
    assert route[0] == APPROACH_START
    assert g.angular_error_deg(model.direction(route[-1]), target) < .01
    for a, b in zip(route, route[1:]):
        assert model.check_path(a, b, left_q5=APPROACH_LEFT) >= .006
    diag = plan['search_diagnostics']
    assert diag['required_path_clearance_m'] == .006
    assert 0 < diag['certificate_nodes_used'] <= diag['certificate_node_limit'] == 4095


def test_planning_and_measured_guards_use_distinct_clearances(model):
    # About 3.85 mm on the old path at 17% joint-linear progress.
    narrow = [a + .17 * (b-a) for a, b in zip(APPROACH_START, NARROW_ENDPOINT)]
    assert .003 < model.check_measured_pose(narrow, left_q5=APPROACH_LEFT) < .006
    with pytest.raises(ValueError, match='directional_start_planning_clearance'):
        model.plan(direction(45, 0), narrow, left_q5=APPROACH_LEFT)
    with pytest.raises(ValueError, match='directional_start_planning_clearance'):
        model.plan_path(narrow, NARROW_ENDPOINT, left_q5=APPROACH_LEFT)
    with pytest.raises(ValueError, match='directional_target_planning_clearance'):
        model.plan_path(APPROACH_START, narrow, left_q5=APPROACH_LEFT)

    measured_right = [.165502, -.241458, .129861, .852354, -.112640]
    measured_left = [.284793, .223206, -.016490, .973059, .140863]
    with pytest.raises(g.DirectionalGeometryError) as caught:
        model.check_measured_pose(measured_right, left_q5=measured_left)
    evidence = caught.value.geometry_failure
    assert evidence['min_clearance_m'] == .003
    assert evidence['clearance_m'] == pytest.approx(.001953, abs=.000002)
    assert evidence['right_link_index'] == 4
    assert evidence['obstacle_kind'] == 'lower_body_cylinder'
