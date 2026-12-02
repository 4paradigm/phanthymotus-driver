"""Point-scoped handback after transient feedback loss; no robot connection."""
import threading
from types import SimpleNamespace

import pytest

from _point_test_helpers import TARGET, assert_released, direct_setup
from directional_backend import DirectionalBackend


def release_rig(monkeypatch, dispatch):
    now = [0.]
    state = {'session_id': 'point-lease', 'release': None}
    calls = []

    def call(action, args):
        calls.append((now[0], action, dict(args)))
        return dispatch(action, args, now[0])

    arm = SimpleNamespace(_management_lock=threading.RLock(), lock=threading.RLock(),
                          status=lambda: dict(state), dispatch=call)
    backend = DirectionalBackend.__new__(DirectionalBackend)
    backend.arm = arm
    monkeypatch.setattr('directional_backend.time.monotonic', lambda: now[0])
    monkeypatch.setattr('directional_backend.time.sleep', lambda seconds: now.__setitem__(0, now[0]+seconds))
    return backend, now, state, calls


def completed():
    return {'state': 'completed', 'authority_released': True, 'physical_confirmed': True}


@pytest.mark.parametrize('transient', ['arm_feedback_stale', 'motion_feedback_stale'])
def test_stop_request_waits_for_fresh_feedback_without_reclaiming(monkeypatch, transient):
    def dispatch(action, args, now):
        assert action == 'stop'
        return {'state': 'error', 'error': transient} if now < .04 else completed()

    backend, now, _, calls = release_rig(monkeypatch, dispatch)
    backend._release({'session_id': 'point-lease', 'secret': 'point-secret'})
    assert now[0] == pytest.approx(.04)
    assert len(calls) == 3
    assert all(action == 'stop' and args == {'session_id': 'point-lease', 'secret': 'point-secret'}
               for _, action, args in calls)


def test_claim_feedback_failure_is_released_after_feedback_recovers(tmp_path, monkeypatch):
    backend, arm, sample, channel, stop, _, fresh, writes, advance = direct_setup(
        tmp_path, monkeypatch, joint_speed_rad_s=1.)
    original_claim = arm._claim
    claim_time = []
    monkeypatch.setattr('directional_backend.time.monotonic', lambda: arm.clock()/1e9)

    def claim_then_stale(**kwargs):
        lease = original_claim(**kwargs)
        fresh[0] = False
        advance(.22)
        claim_time.append(arm.clock())
        return lease

    def wait_for_feedback(seconds):
        # Both the worker's failed read and the first stop request see stale
        # feedback. Recovery allows only handback, never the original target.
        fresh[0] = True
        advance(seconds)

    monkeypatch.setattr(arm, '_claim', claim_then_stale)
    monkeypatch.setattr('directional_backend.time.sleep', wait_for_feedback)
    with pytest.raises(RuntimeError, match='^arm_feedback_stale$') as caught:
        backend.execute(TARGET, .2, stop, lambda *args: None)
    assert caught.value.startup_failure['phase'] == 'claim_feedback'
    assert caught.value.failure_phase == 'claim_feedback'
    assert caught.value.motion_outcome == {
        'pointing_completed': False, 'return_completed': False, 'handback_completed': True}
    assert caught.value.release_failure is None
    assert arm.seq == arm.applied_seq == -1
    assert all(weight == 0. and q == [0.]*10 for _, q, weight in writes)
    assert arm.clock()-claim_time[0] < 11_000_000_000
    assert_released(arm, channel)


def test_persistent_stale_feedback_preserves_failure_and_times_out_within_total_budget(tmp_path, monkeypatch):
    backend, arm, _, _, stop, _, fresh, writes, advance = direct_setup(
        tmp_path, monkeypatch, joint_speed_rad_s=1.)
    original_claim = arm._claim
    request_began = []
    monkeypatch.setattr('directional_backend.time.monotonic', lambda: arm.clock()/1e9)

    def claim_then_stale(**kwargs):
        lease = original_claim(**kwargs)
        fresh[0] = False
        advance(.22)
        request_began.append(arm.clock())
        return lease

    monkeypatch.setattr(arm, '_claim', claim_then_stale)
    with pytest.raises(RuntimeError, match='directional_release_unconfirmed:release_timeout; cause=arm_feedback_stale') as caught:
        backend.execute(TARGET, .2, stop, lambda *args: None)
    failure = caught.value.release_failure
    assert failure['execution_reason'] == 'arm_feedback_stale'
    assert failure['reason'] == 'directional_release_unconfirmed:release_timeout'
    assert failure['state'] == 'no_matching_operation'
    assert failure['release_request_diagnostics']['last_transient_error'] == 'arm_feedback_stale'
    assert failure['release_request_diagnostics']['transient_failures'] > 1
    assert failure['release_request_diagnostics']['elapsed_s'] == pytest.approx(11., abs=.004)
    assert arm.clock()-request_began[0] <= 11_004_000_000
    assert arm.status()['ownership_held']
    assert caught.value.motion_outcome['handback_completed'] is False
    assert not writes and arm.seq == arm.applied_seq == -1


@pytest.mark.parametrize('new_session', ['another-owner', None])
def test_owner_change_during_feedback_wait_is_not_stopped(monkeypatch, new_session):
    def dispatch(action, args, now):
        return {'state': 'error', 'error': 'arm_feedback_stale'}

    backend, now, state, calls = release_rig(monkeypatch, dispatch)

    def change_owner(seconds):
        now[0] += seconds
        state.update(session_id=new_session, release={'session_id': 'another-owner', **completed()})

    monkeypatch.setattr('directional_backend.time.sleep', change_owner)
    with pytest.raises(RuntimeError, match='^directional_release_owner_changed$'):
        backend._release({'session_id': 'point-lease'})
    assert len(calls) == 1
    assert calls[0][1:] == ('stop', {'session_id': 'point-lease'})


def test_feedback_wait_and_handback_share_one_eleven_second_deadline(monkeypatch):
    def dispatch(action, args, now):
        if action == 'stop':
            if now < 9.:
                return {'state': 'error', 'error': 'motion_feedback_stale'}
            return {'state': 'holding', 'operation_id': 'own-stop'}
        assert action == 'finish_status' and args == {'operation_id': 'own-stop'}
        return completed() if now >= 12. else {'state': 'holding', 'operation_id': 'own-stop'}

    backend, now, _, calls = release_rig(monkeypatch, dispatch)
    with pytest.raises(RuntimeError, match='^directional_release_unconfirmed:release_timeout$') as caught:
        backend._release({'session_id': 'point-lease'})
    assert now[0] == pytest.approx(11.)
    assert caught.value.release_request_diagnostics['last_transient_error'] == 'motion_feedback_stale'
    assert all(at < 11. for at, _, _ in calls)
    first_status = next(i for i, (_, action, _) in enumerate(calls) if action == 'finish_status')
    assert all(action == 'finish_status' for _, action, _ in calls[first_status:])


@pytest.mark.parametrize('reason', ['external_control_owned', 'release_result_unknown', 'arm_feedback_invalid'])
def test_nontransient_stop_rejection_is_not_retried(monkeypatch, reason):
    backend, now, _, calls = release_rig(monkeypatch, lambda *args: {'state': 'error', 'error': reason})
    with pytest.raises(RuntimeError, match='^directional_release_unconfirmed:' + reason + '$'):
        backend._release({'session_id': 'point-lease'})
    assert now[0] == 0. and len(calls) == 1


def test_unknown_handback_outcome_is_not_reissued(monkeypatch):
    def dispatch(action, args, now):
        if action == 'stop':
            return {'state': 'holding', 'operation_id': 'own-stop'}
        return {'state': 'unknown', 'reason': 'release_timeout', 'operation_id': 'own-stop'}

    backend, _, _, calls = release_rig(monkeypatch, dispatch)
    with pytest.raises(RuntimeError, match='^directional_release_unconfirmed:release_timeout$'):
        backend._release({'session_id': 'point-lease'})
    assert [action for _, action, _ in calls] == ['stop', 'finish_status']


def test_already_completed_own_handback_requires_no_new_stop(monkeypatch):
    backend, _, state, calls = release_rig(monkeypatch, lambda *args: pytest.fail('unexpected dispatch'))
    state.update(session_id=None, release={'session_id': 'point-lease', **completed()})
    backend._release({'session_id': 'point-lease'})
    assert not calls
