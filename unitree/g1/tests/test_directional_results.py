"""Point outcome classification and compact/persisted diagnostic separation."""
import _point_test_helpers
import json
import threading

import pytest

from directional_pointing import DirectionalPointing
from _point_test_helpers import Backend as LegacyBackend


def test_rejected_planning_keeps_budget_evidence_without_action_id(tmp_path, monkeypatch):
    from directional_kinematics import DirectionalPlanningError
    backend = Backend(tmp_path)
    evidence = {'status': 'budget_exhausted', 'certificate_nodes_used': 4095}
    def reject(*args):
        raise DirectionalPlanningError('directional_geometry_budget_exceeded', evidence)
    monkeypatch.setattr(backend, 'plan', reject)
    # Use this fixture's advertised sector so the injected planning failure,
    # rather than public angle admission, supplies the terminal evidence.
    result = DirectionalPointing(backend).dispatch('point', {'yaw_deg': 20, 'pitch_deg': 20})
    assert result['planning_diagnostics'] == evidence
    assert result['failure_phase'] == 'planning'
    assert result['pointing_completed'] is False
    assert 'action_id' not in result


class Backend(LegacyBackend):
    def __init__(self, directory):
        super().__init__(str(directory))
        self.kinematics.angular_tolerance_deg = 5.
        self.motion_outcome = dict(pointing_completed=True, return_completed=True,
                                   handback_completed=True)
        self.planning = {'selected_path': 'waypoints', 'examined_candidates': 17}
        self.tracking = {'max_abs_error_rad': [.1] * 10, 'trace': list(range(1000))}
        self.correction = {'attempts': [{'from_q_rad': [0.] * 5, 'to_q_rad': [.1] * 5,
                                       'estimated_bias_rad': [.01] * 5}]}
        self.received_waypoints = None
        self.waypoints = [[.1] * 5, [.3] * 5]

    def plan(self, direction, hold):
        result = super().plan(direction, hold)
        return dict(result, planning_diagnostics=self.planning, waypoints_q_rad=self.waypoints)

    def execute(self, target, hold, stop, observe, *, planned_start_q5,
                target_direction=None, planned_waypoints_q5=None):
        self.received_waypoints = planned_waypoints_q5
        self.calls.append(planned_start_q5)
        if self.error:
            observe('moving', [0.] * 5)
            # Handback observations must not overwrite the originating phase.
            observe('releasing', None)
            raise self.error
        observe('holding', [0.] * 5)
        observe('returning', None)
        observe('releasing', None)
        return {'arrival_diagnostics': arrival(True), 'tracking_diagnostics': self.tracking,
                'correction_diagnostics': self.correction, 'motion_outcome': self.motion_outcome}


def arrival(completed):
    return dict(tolerance_deg=5., required_hold_s=1., hold_elapsed_s=1. if completed else .4,
                longest_hold_s=1. if completed else .4, hold_completed=completed)


def invoke(backend):
    done = threading.Event()
    notices = []
    def notify(ident, state, summary, **kwargs):
        notices.append((ident, state, summary))
        done.set()
    card = DirectionalPointing(backend, notify)
    try:
        ticket = card.dispatch('point', dict(yaw_deg=20., pitch_deg=20., hold_s=1.))
        assert ticket['state'] == 'accepted'
        assert done.wait(2)
        receipt = json.loads((backend.receipt_directory / (ticket['action_id'] + '.json')).read_text())
        return notices[0], receipt['result']
    finally:
        card.stop()


def prepared(tmp_path):
    backend = Backend(tmp_path)
    backend.receipt_directory = tmp_path
    return backend


def test_completed_result_persists_diagnostics_without_expanding_canvas(tmp_path):
    backend = prepared(tmp_path)
    (_, state, compact), receipt = invoke(backend)
    assert state == 'completed' and compact['pointing_completed'] is True
    assert receipt['planning_diagnostics'] == backend.planning
    assert receipt['tracking_diagnostics'] == backend.tracking
    assert receipt['correction_diagnostics'] == backend.correction
    assert receipt['motion_outcome'] == backend.motion_outcome
    assert backend.received_waypoints == backend.waypoints
    assert backend.received_waypoints is not backend.waypoints
    for field in ('tracking_diagnostics', 'planning_diagnostics', 'correction_diagnostics', 'motion_outcome'):
        assert field not in compact
    assert len(json.dumps(compact, ensure_ascii=True).encode('ascii')) <= 600


@pytest.mark.parametrize('phase,pointed', [
    ('approach', False), ('holding', False), ('returning', True), ('releasing', True)])
def test_failure_phase_and_partial_success_do_not_turn_error_into_completion(tmp_path, phase, pointed):
    backend = prepared(tmp_path)
    error = RuntimeError('directional_test_failure:' + phase)
    error.failure_phase = phase
    error.motion_outcome = dict(pointing_completed=pointed, return_completed=phase == 'releasing',
                                handback_completed=False)
    error.arrival_diagnostics = arrival(pointed)
    error.tracking_diagnostics = backend.tracking
    error.correction_diagnostics = backend.correction
    error.planning_diagnostics = {'failed_route': 'captured'}
    backend.error = error
    (_, state, compact), receipt = invoke(backend)
    assert state == 'error' and compact['state'] == 'error'
    assert compact['pointing_completed'] is pointed
    assert compact['failure_phase'] == phase
    assert compact['reason'] == str(error)
    assert receipt['motion_outcome'] == error.motion_outcome
    assert receipt['planning_diagnostics'] == error.planning_diagnostics
    assert receipt['tracking_diagnostics'] == backend.tracking
    assert receipt['correction_diagnostics'] == backend.correction
    assert len(json.dumps(compact, ensure_ascii=True).encode('ascii')) <= 600


def test_arrival_hold_is_fallback_when_older_backend_has_no_outcome(tmp_path):
    backend = prepared(tmp_path)
    error = RuntimeError('directional_return_not_reached')
    error.arrival_diagnostics = arrival(True)
    backend.error = error
    (_, state, compact), receipt = invoke(backend)
    assert state == 'error' and compact['pointing_completed'] is True
    assert compact['failure_phase'] == 'returning'
    assert receipt['reason'] == str(error)


def test_full_reason_is_not_truncated_in_persisted_receipt(tmp_path):
    backend = prepared(tmp_path)
    error = RuntimeError('directional_target_not_reached:' + '现场诊断' * 250)
    error.failure_phase = 'holding'
    error.arrival_diagnostics = arrival(False)
    error.tracking_diagnostics = backend.tracking
    backend.error = error
    (_, state, compact), receipt = invoke(backend)
    assert state == 'error' and receipt['reason'] == str(error)
    assert compact['reason'].startswith('directional_target_not_reached:')
    assert compact['arrival']['limit_deg'] == 5. and compact['arrival']['completed'] is False
    assert compact['failure_phase'] == 'holding' and compact['pointing_completed'] is False
    assert len(json.dumps(compact, ensure_ascii=True).encode('ascii')) <= 600


def test_planning_failure_is_classified_before_action_id_or_execution(tmp_path):
    backend = prepared(tmp_path)
    def fail(*args):
        raise ValueError('directional_no_feasible_solution')
    backend.plan = fail
    card = DirectionalPointing(backend)
    result = card.dispatch('point', dict(yaw_deg=20., pitch_deg=20., hold_s=1.))
    assert result == {'error': 'directional_no_feasible_solution', 'failure_phase': 'planning',
                      'pointing_completed': False}
    assert not backend.calls


def test_command_timeout_evidence_stays_in_full_receipt(tmp_path):
    backend = prepared(tmp_path)
    error = RuntimeError('command_timeout')
    error.failure_phase = 'correcting'
    error.command_diagnostics = {'max_submit_gap_ns': 196_000_000, 'watchdog_ns': 150_000_000,
                                 'last_packet': {'seq': 12, 'valid_until_ns': 999_000_000}}
    error.arrival_diagnostics = arrival(False)
    backend.error = error
    (_, state, compact), receipt = invoke(backend)
    assert state == 'error' and compact['reason'] == 'command_timeout'
    assert receipt['command_diagnostics'] == error.command_diagnostics
    assert 'command_diagnostics' not in compact
    assert len(json.dumps(compact, ensure_ascii=True)) <= 600


def test_sampled_clearance_evidence_is_persisted_and_compact_distance_is_visible(tmp_path):
    backend = prepared(tmp_path)
    error = RuntimeError('directional_guard:directional_measured_body_clearance')
    error.failure_phase = 'approach'
    error.arrival_diagnostics = arrival(False)
    error.envelope_failure = {
        'predicate': 'measured_body_clearance', 'clearance_m': .0029, 'min_clearance_m': .003,
        'right_link_index': 4, 'right_box_index': 1, 'obstacle_kind': 'body_cylinder',
        'left_q_rad': [.1]*5, 'right_q_rad': [.2]*5, 'feedback_ns': 123456789,
        'command_q_rad': [.3]*10, 'segment_start_q_rad': [.2]*5, 'segment_end_q_rad': [.4]*5}
    backend.error = error
    (_, state, compact), receipt = invoke(backend)
    assert state == 'error' and compact['pointing_completed'] is False
    assert receipt['envelope_failure'] == error.envelope_failure
    assert compact['envelope_failure']['clearance_m'] == .0029
    assert compact['envelope_failure']['min_clearance_m'] == .003
    assert compact['envelope_failure']['obstacle_kind'] == 'body_cylinder'
    assert 'right_q_rad' not in compact['envelope_failure']
    assert len(json.dumps(compact, ensure_ascii=True)) <= 600
