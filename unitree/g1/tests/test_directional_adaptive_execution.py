"""Piecewise point paths and bounded measured-direction correction, offline only."""
import math
import threading

import pytest

from _point_test_helpers import FIELD_START, TARGET, assert_released, direct_setup


LEFT = [.2875854671, .2309480011, -.0180961806, .9727954865, .0932013169]


def direction(yaw, pitch):
    y, p = map(math.radians, (yaw, pitch))
    return [math.cos(y)*math.cos(p), math.sin(y)*math.cos(p), math.sin(p)]


def on_segment(q, a, b, tolerance=1e-8):
    span = [y-x for x, y in zip(a, b)]
    axis = max(range(5), key=lambda i: abs(span[i]))
    if abs(span[axis]) < tolerance:
        return max(abs(x-y) for x, y in zip(q, a)) <= tolerance
    f = (q[axis]-a[axis])/span[axis]
    return (-tolerance <= f <= 1+tolerance and
            max(abs(value-(start+f*delta)) for value, start, delta in zip(q, a, span)) <= tolerance)


def install_route(backend, monkeypatch, start, middle, target):
    def plan_path(a, b, *, left_q5=None):
        if list(a) == start and list(b) == target:
            return [start[:], middle[:], target[:]]
        return [list(a), list(b)]
    monkeypatch.setattr(backend.kinematics, 'plan_path', plan_path)


def record_phases(channel, monkeypatch):
    phase = ['moving']
    writes = []
    original = channel.publish_point_position

    def publish(q, *, weight):
        writes.append((phase[0], list(q), weight))
        return original(q, weight=weight)

    monkeypatch.setattr(channel, 'publish_point_position', publish)
    return phase, writes


def test_piecewise_route_never_shortcuts_corner_and_returns_in_reverse(tmp_path, monkeypatch):
    backend, arm, sample, channel, stop, _, _, timed_writes, _ = direct_setup(
        tmp_path, monkeypatch, angular_tolerance_deg=5., joint_speed_rad_s=1.)
    start, middle, target = [0.]*5, [.2, 0., 0., 0., 0.], TARGET[:]
    install_route(backend, monkeypatch, start, middle, target)
    phase, writes = record_phases(channel, monkeypatch)
    result = backend.execute(target, .2, stop, lambda name, q: phase.__setitem__(0, name),
                             planned_waypoints_q5=[start, middle, target])
    assert result['arrival_diagnostics']['hold_completed']
    outbound = [q[5:] for name, q, _ in writes if name in ('moving', 'holding')]
    returning = [q[5:] for name, q, _ in writes if name == 'returning']
    for values, first, second, third in ((outbound, start, middle, target),
                                        (returning, target, middle, start)):
        assert values
        assert any(max(abs(x-y) for x, y in zip(q, second)) < 1e-10 for q in values)
        assert all(on_segment(q, first, second) or on_segment(q, second, third) for q in values)
        corner = next(i for i, q in enumerate(values) if max(abs(x-y) for x, y in zip(q, second)) < 1e-10)
        assert all(on_segment(q, first, second) for q in values[:corner])
        assert all(on_segment(q, second, third) for q in values[corner:])
    for before, after in zip(timed_writes, timed_writes[1:]):
        assert max(abs(a-b) for a, b in zip(before[1], after[1])) <= (after[0]-before[0])/1e9+1e-9
    assert max(abs(a-b) for a, b in zip(sample['q'][5:], start)) < .04
    assert_released(arm, channel)


def test_cancel_after_route_corner_confirms_handback(tmp_path, monkeypatch):
    backend, arm, _, channel, stop, _, _, _, _ = direct_setup(
        tmp_path, monkeypatch, angular_tolerance_deg=5., joint_speed_rad_s=1.)
    start, middle, target = [0.]*5, [.2, 0., 0., 0., 0.], TARGET[:]
    install_route(backend, monkeypatch, start, middle, target)
    cancelled = []

    def observe(phase, q):
        if phase == 'moving' and q is not None and q[3] > .03:
            assert abs(q[0]-.2) < 1e-8
            cancelled.append(q)
            stop.set()

    with pytest.raises(RuntimeError, match='^cancelled$'):
        backend.execute(target, .4, stop, observe, planned_waypoints_q5=[start, middle, target])
    assert cancelled
    assert_released(arm, channel)


def biased_setup(tmp_path, monkeypatch, yaw, pitch, *, bias=.12, ignore_correction=False, **config):
    values = direct_setup(tmp_path, monkeypatch, angular_tolerance_deg=5.,
                          joint_speed_rad_s=1., **config)
    backend, arm, sample, channel = values[:4]
    sample['q'][:] = LEFT+FIELD_START
    goal = direction(yaw, pitch)
    plan = backend.plan(goal, 1.)
    nominal = plan['target_q_rad'][:]
    original = channel.publish_point_position
    phase = ['moving']
    seen_correction = [False]
    writes = []
    issued = []
    submit = backend._submit

    def record_submit(lease, seq, reference, frame, bounds):
        result = submit(lease, seq, reference, frame, bounds)
        if list(reference[5:]) == nominal and not issued:
            issued.append(arm.clock())
        return result

    monkeypatch.setattr(backend, '_submit', record_submit)

    def publish(q, *, weight):
        result = original(q, weight=weight)
        if phase[0] == 'correcting':
            if not seen_correction[0]:
                assert weight >= 1.
                assert issued and arm.clock()-issued[0] >= 250_000_000
            seen_correction[0] = True
        if phase[0] not in ('returning', 'releasing'):
            if ignore_correction and seen_correction[0]:
                sample['q'][5:] = nominal
            sample['q'][5] += bias
        writes.append((arm.clock(), phase[0], list(q[5:]), weight))
        return result

    monkeypatch.setattr(channel, 'publish_point_position', publish)
    return values, goal, plan, phase, writes


def run_biased(values, goal, plan, phase, *, observe=None):
    backend, _, _, _, stop = values[:5]

    def update(name, q):
        phase[0] = name
        if observe is not None:
            observe(name, q)

    return backend.execute(plan['target_q_rad'], 1., stop, update,
                           planned_start_q5=plan['start_q_rad'],
                           planned_waypoints_q5=plan['waypoints_q_rad'], target_direction=goal)


@pytest.mark.parametrize('yaw,pitch', [(0., 0.), (20., 20.)])
def test_stable_measured_bias_is_corrected_then_held_for_a_full_second(tmp_path, monkeypatch, yaw, pitch):
    values, goal, plan, phase, writes = biased_setup(tmp_path, monkeypatch, yaw, pitch)
    backend, arm, _, channel = values[:4]
    before = backend.kinematics.evaluate(
        [q+(.12 if i == 0 else 0.) for i, q in enumerate(plan['target_q_rad'])], goal)
    assert before['angular_error_deg'] > 5.
    result = run_biased(values, goal, plan, phase)
    arrival = result['arrival_diagnostics']
    assert arrival['hold_completed'] and arrival['hold_elapsed_s'] >= 1.
    assert arrival['angular_error_deg'] <= 5.
    attempts = result['correction_diagnostics']['attempts']
    assert 1 <= len(attempts) <= 3
    assert any(name == 'correcting' for _, name, _, _ in writes)
    for attempt in attempts:
        assert max(abs(a-b) for a, b in zip(attempt['to_q_rad'], attempt['from_q_rad'])) <= .06+1e-9
        assert max(abs(a-b) for a, b in zip(attempt['to_q_rad'], plan['target_q_rad'])) <= .15+1e-9
    assert_released(arm, channel)


def test_direction_correction_can_be_explicitly_disabled(tmp_path, monkeypatch):
    values, goal, plan, phase, writes = biased_setup(
        tmp_path, monkeypatch, 20., 20., correction_max_attempts=0)
    with pytest.raises(RuntimeError, match='directional_target_not_reached') as failure:
        run_biased(values, goal, plan, phase)
    assert not failure.value.correction_diagnostics['attempts']
    assert not any(name == 'correcting' for _, name, _, _ in writes)
    assert_released(values[1], values[3])


def test_nonresponsive_feedback_exhausts_bounded_corrections_without_false_success(tmp_path, monkeypatch):
    values, goal, plan, phase, writes = biased_setup(
        tmp_path, monkeypatch, 20., 20., bias=.24, ignore_correction=True)
    with pytest.raises(RuntimeError) as failure:
        run_biased(values, goal, plan, phase)
    attempts = failure.value.correction_diagnostics['attempts']
    assert len(attempts) == 3
    assert not failure.value.arrival_diagnostics['hold_completed']
    for attempt in attempts:
        assert max(abs(a-b) for a, b in zip(attempt['to_q_rad'], attempt['from_q_rad'])) <= .06+1e-9
        assert max(abs(a-b) for a, b in zip(attempt['to_q_rad'], plan['target_q_rad'])) <= .15+1e-9
    assert_released(values[1], values[3])


def test_cancel_during_direction_correction_still_confirms_release(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    cancelled = []

    def observe(name, q):
        if name == 'correcting':
            cancelled.append(name)
            values[4].set()

    with pytest.raises(RuntimeError, match='^cancelled$'):
        run_biased(values, goal, plan, phase, observe=observe)
    assert cancelled
    assert_released(values[1], values[3])


def test_correction_cannot_skip_a_rejected_actual_feedback_path(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend = values[0]
    path = backend.kinematics.check_path
    rejected = []

    def check(start, target, **kwargs):
        # At a correction request, actual shoulder pitch differs from the
        # outgoing reference by the plant's known .12 rad offset.
        if abs(start[0]-(plan['target_q_rad'][0]+.12)) < .01:
            rejected.append((list(start), list(target)))
            raise ValueError('directional_body_clearance')
        return path(start, target, **kwargs)

    monkeypatch.setattr(backend.kinematics, 'check_path', check)
    with pytest.raises(RuntimeError) as failure:
        run_biased(values, goal, plan, phase)
    assert rejected
    assert not failure.value.arrival_diagnostics['hold_completed']
    assert_released(values[1], values[3])


def test_correction_near_joint_limit_uses_valid_direction_alternative(tmp_path, monkeypatch):
    values = direct_setup(tmp_path, monkeypatch, angular_tolerance_deg=5., joint_speed_rad_s=1.)
    backend, arm, sample, channel, stop, _, _, writes, _ = values
    sample['q'][:] = LEFT+FIELD_START
    target = TARGET[:]
    target[0] = arm.limits[5][0]+.01
    target[4] = FIELD_START[4]
    goal = backend.kinematics.direction(target)
    phase = ['moving']
    original = channel.publish_point_position

    def publish(q, *, weight):
        result = original(q, weight=weight)
        if phase[0] not in ('returning', 'releasing'):
            sample['q'][5] += .12
        return result

    monkeypatch.setattr(channel, 'publish_point_position', publish)
    assert target[0]-.12 < arm.limits[5][0]  # Component-wise subtraction would be invalid.
    result = backend.execute(target, 1., stop, lambda name, q: phase.__setitem__(0, name),
                             target_direction=goal, planned_waypoints_q5=[FIELD_START, target])
    assert writes
    assert result['arrival_diagnostics']['hold_completed']
    assert result['arrival_diagnostics']['angular_error_deg'] <= 5.
    attempts = result['correction_diagnostics']['attempts']
    assert 1 <= len(attempts) <= 3
    for attempt in attempts:
        assert max(abs(a-b) for a,b in zip(attempt['to_q_rad'],attempt['from_q_rad'])) <= .06+1e-9
        assert max(abs(a-b) for a,b in zip(attempt['to_q_rad'],target)) <= .15+1e-9
    for _, q, _ in writes:
        assert all(low <= value <= high for value, (low, high) in zip(q, arm.limits))
    assert_released(arm, channel)


@pytest.mark.parametrize('boundary', ['step', 'cumulative'])
def test_correction_route_cannot_detour_outside_its_bounded_box(tmp_path, monkeypatch, boundary):
    values, goal, plan, phase, writes = biased_setup(
        tmp_path, monkeypatch, 20., 20., bias=.24 if boundary == 'cumulative' else .12,
        ignore_correction=boundary == 'cumulative')
    backend, arm, _, channel = values[:4]
    original = backend.kinematics.plan_path
    injected = []

    def detour(start, target, **kwargs):
        offset = max(abs(a-b) for a, b in zip(start, plan['target_q_rad']))
        if boundary == 'step' or offset >= .119:
            via = list(start)
            if boundary == 'step':
                via[1] += .07  # Hard-limit valid, but larger than one correction.
            else:
                via[0] = plan['target_q_rad'][0]-.18  # One step, but too much total correction.
            assert all(low <= value <= high for value, (low, high) in zip(via, arm.limits[5:]))
            assert max(abs(a-b) for a, b in zip(target, start)) <= .06+1e-9
            assert max(abs(a-b) for a, b in zip(target, plan['target_q_rad'])) <= .15+1e-9
            injected.append((arm.clock(), list(start), via))
            return [list(start), via, list(target)]
        return original(start, target, **kwargs)

    monkeypatch.setattr(backend.kinematics, 'plan_path', detour)
    with pytest.raises(RuntimeError, match='directional_correction_rejected') as failure:
        run_biased(values, goal, plan, phase)
    assert injected and not failure.value.arrival_diagnostics['hold_completed']
    at, start, _ = injected[0]
    # A rejected future path must leave the last certified reference in place;
    # no partial traversal of the oversized detour may be emitted.
    after = [q for stamp, name, q, _ in writes if stamp >= at and name != 'releasing']
    assert all(max(abs(a-b) for a, b in zip(q, start)) < 1e-8 for q in after)
    assert_released(arm, channel)


def test_late_correction_plan_is_superseded_after_successful_hold(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, sample, channel = values[:4]
    entered, release, finished = threading.Event(), threading.Event(), threading.Event()
    path = backend.kinematics.plan_path
    publish = channel.publish_point_position
    original_thread = threading.Thread
    phases = []

    def blocked_plan(*args, **kwargs):
        entered.set()
        assert release.wait(2.), 'test did not release the correction planner'
        return path(*args, **kwargs)

    def observed_thread(*args, **kwargs):
        if kwargs.get('name') == 'g1-point-correction-plan':
            target = kwargs['target']

            def finish():
                try:
                    target()
                finally:
                    finished.set()

            kwargs['target'] = finish
        return original_thread(*args, **kwargs)

    def recovered(q, *, weight):
        result = publish(q, weight=weight)
        if entered.is_set():
            sample['q'][5:] = q[5:]  # Bias disappears while read-only planning waits.
        return result

    def observe(name, q):
        phases.append(name)
        if name == 'returning':
            assert entered.is_set()
            release.set()
            assert finished.wait(2.), 'planner did not finish after being released'

    monkeypatch.setattr(backend.kinematics, 'plan_path', blocked_plan)
    monkeypatch.setattr(channel, 'publish_point_position', recovered)
    monkeypatch.setattr(threading, 'Thread', observed_thread)
    try:
        result = run_biased(values, goal, plan, phase, observe=observe)
    finally:
        release.set()
        if entered.is_set():
            assert finished.wait(2.)
    assert result['arrival_diagnostics']['hold_completed']
    assert result['motion_outcome']['return_completed']
    assert not any(name == 'correcting' for name in phases[phases.index('returning'):])
    attempts = result['correction_diagnostics']['attempts']
    assert len(attempts) == 1 and 'superseded' in attempts[0]['reason']
    assert_released(arm, channel)


def test_real_crossbody_downward_direction_executes_detour_and_return(tmp_path, monkeypatch):
    backend, arm, sample, channel, stop, _, _, _, _ = direct_setup(
        tmp_path, monkeypatch, isolate_geometry=False, angular_tolerance_deg=5., joint_speed_rad_s=1.)
    sample['q'][:] = LEFT+FIELD_START
    goal = direction(90., -60.)
    plan = backend.plan(goal, .2)
    assert len(plan['waypoints_q_rad']) == 3
    phase, writes = record_phases(channel, monkeypatch)
    result = backend.execute(plan['target_q_rad'], .2, stop,
        lambda name, q: phase.__setitem__(0, name), planned_start_q5=plan['start_q_rad'],
        planned_waypoints_q5=plan['waypoints_q_rad'], target_direction=goal)
    assert result['arrival_diagnostics']['hold_completed']
    assert result['arrival_diagnostics']['angular_error_deg'] <= 5.
    assert result['motion_outcome']['return_completed']
    middle = plan['waypoints_q_rad'][1]
    assert any(max(abs(a-b) for a, b in zip(q[5:], middle)) < 1e-10
               for name, q, _ in writes if name == 'returning')
    assert max(abs(a-b) for a, b in zip(sample['q'][5:], FIELD_START)) < .04
    assert_released(arm, channel)


def test_slow_prepare_exhausts_total_deadline_before_claim_or_output(tmp_path, monkeypatch):
    backend, arm, _, _, stop, _, _, writes, advance = direct_setup(tmp_path, monkeypatch)
    dispatch = backend.motion.dispatch
    prepared = []

    def slow_prepare(action, args):
        result = dispatch(action, args)
        if action == 'prepare_operator_session':
            prepared.append(result)
            advance(96.)
        return result

    monkeypatch.setattr(backend.motion, 'dispatch', slow_prepare)
    monkeypatch.setattr(arm, '_claim', lambda **kwargs: pytest.fail('expired task claimed the arm'))
    with pytest.raises(RuntimeError, match='^directional_execution_timeout$') as failure:
        backend.execute(TARGET, .2, stop, lambda *_: None)
    assert prepared and not writes
    assert arm.session_id is None and not arm.status()['ownership_held']
    assert not failure.value.motion_outcome['pointing_completed']


def test_correction_planner_result_is_rejected_after_actual_feedback_drift(tmp_path, monkeypatch):
    values, goal, plan, phase, writes = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, sample, channel = values[:4]
    entered, release, finished = threading.Event(), threading.Event(), threading.Event()
    original_thread = threading.Thread
    path = backend.kinematics.plan_path
    publish = channel.publish_point_position
    drifted = []

    def blocked_plan(*args, **kwargs):
        entered.set()
        assert release.wait(2.)
        return path(*args, **kwargs)

    def observed_thread(*args, **kwargs):
        if kwargs.get('name') == 'g1-point-correction-plan':
            target = kwargs['target']

            def finish():
                try:
                    target()
                finally:
                    finished.set()

            kwargs['target'] = finish
        return original_thread(*args, **kwargs)

    def drift(q, *, weight):
        result = publish(q, weight=weight)
        if drifted and phase[0] not in ('returning', 'releasing'):
            sample['q'][5] += .01
        return result

    def observe(name, q):
        if entered.is_set() and not drifted:
            drifted.append(arm.clock())
            sample['q'][5] += .01
            release.set()
            assert finished.wait(2.)

    monkeypatch.setattr(backend.kinematics, 'plan_path', blocked_plan)
    monkeypatch.setattr(channel, 'publish_point_position', drift)
    monkeypatch.setattr(threading, 'Thread', observed_thread)
    try:
        with pytest.raises(RuntimeError, match='^directional_correction_feedback_changed$') as failure:
            run_biased(values, goal, plan, phase, observe=observe)
    finally:
        release.set()
        if entered.is_set():
            assert finished.wait(2.)
    assert drifted
    assert failure.value.correction_diagnostics['attempts'][0]['reason'] == 'feedback_changed'
    assert not any(name == 'correcting' for _, name, _, _ in writes)
    assert_released(arm, channel)


def test_persistent_bias_through_return_reports_return_failure_after_pointing_success(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    _, arm, sample, channel = values[:4]
    publish = channel.publish_point_position
    phases = set()

    def persistent(q, *, weight):
        result = publish(q, weight=weight)
        # The common biased fixture already adds .12 during approach,
        # correction and hold. Keep it throughout return as well; handback
        # alone ends this synthetic plant override.
        if phase[0] == 'returning':
            sample['q'][5] += .12
        phases.add(phase[0])
        return result

    monkeypatch.setattr(channel, 'publish_point_position', persistent)
    with pytest.raises(RuntimeError, match='^directional_return_not_reached$') as failure:
        run_biased(values, goal, plan, phase)
    assert {'moving', 'correcting', 'holding', 'returning'} <= phases
    outcome = failure.value.motion_outcome
    assert outcome == {'pointing_completed': True, 'return_completed': False,
                       'handback_completed': True}
    assert failure.value.failure_phase == 'returning'
    arrival = failure.value.arrival_diagnostics
    assert arrival['hold_completed'] and arrival['hold_elapsed_s'] >= 1.
    assert arrival['angular_error_deg'] <= 5.
    assert_released(arm, channel)


def test_correction_tries_next_direction_candidate_after_first_path_rejection(tmp_path, monkeypatch):
    values, goal, plan, phase, writes = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, _, channel = values[:4]
    candidates = []
    checked = []

    def candidate_poses(command_q5, nominal_q5, measured_q5, target_direction, *,
                        max_step_rad, max_total_rad):
        assert list(nominal_q5) == plan['target_q_rad']
        assert max_step_rad == .06 and max_total_rad == .15
        first, second = list(command_q5), list(command_q5)
        first[0] -= .05
        second[0] -= .06
        candidates[:] = [first, second]
        return candidates

    def path(start, target, **kwargs):
        checked.append(list(target))
        if list(target) == candidates[0]:
            raise ValueError('directional_body_clearance:first_candidate')
        assert list(target) == candidates[1]
        return [list(start), list(target)]

    monkeypatch.setattr(backend.kinematics, 'correction_candidates', candidate_poses, raising=False)
    monkeypatch.setattr(backend.kinematics, 'plan_path', path)
    result = run_biased(values, goal, plan, phase)
    assert checked == candidates
    assert result['arrival_diagnostics']['hold_completed']
    assert result['arrival_diagnostics']['angular_error_deg'] <= 5.
    assert result['arrival_diagnostics']['hold_elapsed_s'] >= 1.
    attempt = result['correction_diagnostics']['attempts'][0]
    assert attempt['to_q_rad'] == candidates[1]
    assert attempt['candidate_rejections']
    assert 'first_candidate' in str(attempt['candidate_rejections'])
    for _, _, q, _ in writes:
        assert all(low <= v <= high for v, (low, high) in zip(q, arm.limits[5:]))
    assert_released(arm, channel)


def test_all_direction_candidates_rejected_keep_last_certified_output_and_reason(tmp_path, monkeypatch):
    values, goal, plan, phase, writes = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, _, channel = values[:4]
    candidates = []
    checked = []
    began_rejection = []

    def candidate_poses(command_q5, nominal_q5, measured_q5, target_direction, **kwargs):
        candidates[:] = [list(command_q5), list(command_q5)]
        candidates[0][0] -= .05
        candidates[1][0] -= .06
        return candidates

    def path(start, target, **kwargs):
        checked.append(list(target))
        if not began_rejection:
            began_rejection.append(arm.clock())
        raise ValueError('directional_body_clearance:all_candidates')

    monkeypatch.setattr(backend.kinematics, 'correction_candidates', candidate_poses, raising=False)
    monkeypatch.setattr(backend.kinematics, 'plan_path', path)
    with pytest.raises(RuntimeError, match='directional_correction_rejected') as failure:
        run_biased(values, goal, plan, phase)
    assert checked == candidates
    assert not failure.value.arrival_diagnostics['hold_completed']
    assert not any(name == 'correcting' for _, name, _, _ in writes)
    attempt = failure.value.correction_diagnostics['attempts'][0]
    assert len(attempt['candidate_rejections']) == len(candidates)
    assert 'all_candidates' in str(attempt['candidate_rejections'])
    after = [q for stamp, name, q, _ in writes if stamp >= began_rejection[0] and name != 'releasing']
    assert all(max(abs(a-b) for a,b in zip(q,plan['target_q_rad'])) < 1e-10 for q in after)
    for _, _, q, _ in writes:
        assert all(low <= v <= high for v, (low, high) in zip(q, arm.limits[5:]))
    assert_released(arm, channel)


def test_recorded_backward_elbow_limit_bias_can_correct_direction_without_exceeding_limit(tmp_path, monkeypatch):
    # The target and bias reproduce the supplied -180/0 receipt, while the
    # plant is synthetic. Geometry is isolated here so this test exercises
    # bounded candidate generation + real FK + execution and hold semantics.
    backend, arm, sample, channel, stop, _, _, writes, _ = direct_setup(
        tmp_path, monkeypatch, angular_tolerance_deg=5., joint_speed_rad_s=1.)
    sample['q'][:] = [.2865428328514099, .22313429415225983, -.010845723561942577,
                      .9726397395133972, .18105767667293549] + FIELD_START
    nominal = [1.0495992078930527, -.33165, -.09136783815360472,
               2.0944, -.11154916882514954]
    bias = [-.06351319696013036, .026951085710525513, -.000994588067765978,
            -.05281526985168439, .0004793703556060791]
    goal = direction(-180., 0.)
    measured = [q+b for q,b in zip(nominal,bias)]
    assert backend.kinematics.evaluate(measured,goal)['angular_error_deg'] == pytest.approx(6.733812181)
    assert nominal[3]-bias[3] > arm.limits[8][1]  # The old component-wise correction failed here.
    phase = ['moving']
    publish = channel.publish_point_position

    def biased(q, *, weight):
        result = publish(q,weight=weight)
        if phase[0] not in ('returning','releasing'):
            sample['q'][5:] = [a+b for a,b in zip(q[5:],bias)]
        return result

    monkeypatch.setattr(channel,'publish_point_position',biased)
    result = backend.execute(nominal,1.,stop,lambda name,q: phase.__setitem__(0,name),
                             planned_start_q5=FIELD_START,
                             planned_waypoints_q5=[FIELD_START,nominal],target_direction=goal)
    arrival = result['arrival_diagnostics']
    assert arrival['hold_completed'] and arrival['hold_elapsed_s'] >= 1.
    assert arrival['angular_error_deg'] <= 5.
    assert result['motion_outcome']['pointing_completed']
    assert 1 <= len(result['correction_diagnostics']['attempts']) <= 3
    for attempt in result['correction_diagnostics']['attempts']:
        assert max(abs(a-b) for a,b in zip(attempt['to_q_rad'],attempt['from_q_rad'])) <= .06+1e-9
        assert max(abs(a-b) for a,b in zip(attempt['to_q_rad'],nominal)) <= .15+1e-9
    for _, q, _ in writes:
        assert all(low <= v <= high for v, (low, high) in zip(q, arm.limits))
    assert_released(arm, channel)


def test_two_slow_correction_observers_do_not_share_one_command_ttl(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    _, arm, sample, channel, _, _, _, _, advance = values
    callbacks = []

    def observer(name, q):
        if name == 'correcting' and len(callbacks) < 2:
            before = arm.clock()
            advance(.09)
            callbacks.append((before,arm.clock()))
            assert arm.state == 'active'
            assert arm.clock()-sample['arm_ns'] == 0

    result = run_biased(values,goal,plan,phase,observe=observer)
    assert len(callbacks) == 2
    assert result['arrival_diagnostics']['hold_completed']
    command = result['command_diagnostics']
    assert command['ttl_ms'] == 150
    assert 80. <= command['max_submit_gap_ms'] < 150.
    assert command['submit_count'] > 10
    assert_released(arm,channel)


def test_real_producer_stall_still_times_out_with_fresh_feedback(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, sample, channel, _, _, _, _, advance = values
    submitted = []
    stalled = []
    original = backend._submit

    def submit(*args, **kwargs):
        result = original(*args,**kwargs)
        submitted.append(arm.clock())
        return result

    def observer(name,q):
        if name == 'correcting' and not stalled:
            before = len(submitted)
            advance(.17)
            assert arm.clock()-sample['arm_ns'] == 0
            assert arm.reason == 'command_timeout'
            stalled.append(before)

    monkeypatch.setattr(backend,'_submit',submit)
    with pytest.raises(RuntimeError,match='^command_timeout$') as failure:
        run_biased(values,goal,plan,phase,observe=observer)
    assert stalled and len(submitted) == stalled[0]
    diagnostics = failure.value.command_diagnostics
    assert diagnostics['ttl_ms'] == 150
    assert diagnostics['failure']['packet_expired'] is True
    assert diagnostics['failure']['packet_age_ms'] >= 150.
    assert diagnostics['last_packet']['phase'] == 'correction_transition'
    assert not failure.value.motion_outcome['pointing_completed']
    assert_released(arm,channel)


def test_stop_during_transition_observer_prevents_further_renewal(tmp_path, monkeypatch):
    values, goal, plan, phase, _ = biased_setup(tmp_path, monkeypatch, 20., 20.)
    backend, arm, _, channel, stop, _, _, _, advance = values
    submitted = []
    stopped = []
    original = backend._submit

    def submit(*args,**kwargs):
        result = original(*args,**kwargs)
        submitted.append(arm.clock())
        return result

    def observer(name,q):
        if name == 'correcting' and not stopped:
            advance(.09)
            stopped.append(len(submitted))
            stop.set()

    monkeypatch.setattr(backend,'_submit',submit)
    with pytest.raises(RuntimeError,match='^cancelled$') as failure:
        run_biased(values,goal,plan,phase,observe=observer)
    assert stopped and len(submitted) == stopped[0]
    assert failure.value.command_diagnostics['failure']['packet_expired'] is False
    assert failure.value.motion_outcome['handback_completed'] is True
    assert_released(arm,channel)
