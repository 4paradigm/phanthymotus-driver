"""Exercise the real ControlSink with independently supplied physical feedback."""

import pytest

from test_control_sink import ControlSink, FakeClock, Verdict, descriptor_dict, message, sync_descriptor


class Plant:
    def __init__(self, raw=None, apply=None, **sink_options):
        self.wall, self.mono = FakeClock(1_780_000_000_000), FakeClock(0)
        self.applied, self.holds = [], []
        self.measured = [0.0, 0.0]
        self.sink = ControlSink(raw or sync_descriptor(), apply or self.apply, clock=self.mono,
                                wall_clock=self.wall, on_watchdog=lambda: self.holds.append(self.mono.now),
                                **sink_options)

    def apply(self, values, gripper):
        assert gripper is None
        self.applied.append(values)  # queuing a target must not change physical position

    def advance(self, ms, wall=None):
        self.mono.advance(ms)
        self.wall.advance(ms if wall is None else wall)

    def state(self, **patch):
        return dict(schema="motus.sync_chunk/1", kind="state", stamp_ms=self.wall.now,
                    values=self.measured.copy(), ready=True, stationary=True, holder=None) | patch

    def step(self, n=0, **patch):
        return message(self.wall, [0.01, -0.01], seq=n + 1,
                       execution_mode="sync_chunk", session_id="run1", generation=1, chunk_id=1,
                       chunk_deadline_ms=self.wall.now + 400, chunk=dict(index=n, size=2),
                       obs_state=self.measured.copy()) | patch

    def more(self, first, **patch):
        return first | dict(stamp_ms=self.wall.now, seq=first['seq'] + 1,
                            chunk=dict(index=1, size=first['chunk']['size'])) | patch

    def start(self, **patch):
        assert self.sink.sync_feedback(self.state())['ready'] is True
        first = self.step(**patch)
        assert self.sink.submit(first).applied
        return first

    def held(self):
        token = self.sink.sync_abort_token
        assert self.holds and token is not None
        assert self.sink.drain_receipts() == []
        self.advance(1)
        assert self.sink.sync_feedback(self.state(), token=token, aborted=True) is not None
        receipt, = self.sink.drain_receipts()
        assert receipt['status'] == 'aborted' and receipt['stationary'] is True
        return receipt


def test_frozen_obs_outlives_continuous_limit_but_only_physical_done_is_completed():
    p = Plant()
    first = p.start(obs_stamp_ms=p.wall.now - 490)
    assert p.applied != [tuple(p.measured)]
    p.advance(40)
    assert p.sink.sync_feedback(p.state(stationary=False))['ready'] is False
    final = p.sink.submit(p.more(first))
    assert final.applied and final.sync_token is not None
    assert p.sink.drain_receipts() == []   # apply and tick are not the plant's completion signal
    assert p.sink.tick() is None
    assert p.sink.sync_feedback(p.state(), token=final.sync_token, completed=True) is None
    p.advance(1)
    for kwargs in ({'completed': True}, {'token': object(), 'completed': True}, {'token': final.sync_token}):
        assert p.sink.sync_feedback(p.state(), **kwargs) is None
    assert p.sink.sync_feedback(p.state(stationary=False), token=final.sync_token, completed=True) is None
    p.measured[:] = p.applied[-1]
    assert p.sink.sync_feedback(p.state(), token=final.sync_token, completed=True)['ready'] is True
    receipt, = p.sink.drain_receipts()
    assert receipt == dict(schema='motus.sync_chunk/1', kind='terminal', source='vla', session_id='run1',
                           generation=1, chunk_id=1, status='completed', stationary=True, stamp_ms=p.wall.now)
    p.advance(1)
    assert p.sink.sync_feedback(p.state(), token=final.sync_token, completed=True) is None
    assert not p.sink.submit(first).applied
    assert p.sink.submit(p.step(chunk_id=2, seq=3)).applied


@pytest.mark.parametrize('fail', ['unadvertised', 'no-feedback', 'stale-feedback', 'future-feedback', 'not-ready',
                                  'moving', 'another-holder', 'drift', 'too-old-obs', 'too-big', 'deadline', 'future-step'])
def test_first_step_checks_fresh_stationary_measured_state_and_sync_budget(fail):
    p = Plant(descriptor_dict() if fail == 'unadvertised' else None)
    sample = p.state(**{'stale-feedback': dict(stamp_ms=p.wall.now - 201),
                        'future-feedback': dict(stamp_ms=p.wall.now + 1), 'not-ready': dict(ready=False),
                        'moving': dict(stationary=False), 'another-holder': dict(holder='someone')}.get(fail, {}))
    if fail != 'no-feedback':
        p.sink.sync_feedback(sample)
    patch = {'too-old-obs': dict(obs_stamp_ms=p.wall.now - 501), 'too-big': dict(chunk=dict(index=0, size=4)),
             'drift': dict(obs_state=[0.031, 0]), 'deadline': dict(chunk_deadline_ms=p.wall.now + 401),
             'future-step': dict(stamp_ms=p.wall.now + 1)}.get(fail, {})
    assert not p.sink.submit(p.step(**patch)).applied and not p.applied
    assert p.sink.sync_abort_token is None and p.sink.drain_receipts() == []


@pytest.mark.parametrize('patch', [dict(seq=3), dict(chunk=dict(index=0, size=2)), dict(obs_state=[0.01, 0]),
                                   dict(gripper=0), dict(dof=True), dict(chunk=dict(index=1, size=3)),
                                   dict(values=[2, 0])])
def test_bad_followup_never_applies(patch):
    p = Plant()
    first = p.start()
    p.advance(25)
    assert not p.sink.submit(p.more(first, **patch)).applied
    assert len(p.applied) == 1 and p.sink.drain_receipts() == []


@pytest.mark.parametrize('bad', ['priority', 'stale', 'oversized-ttl', 'future', 'nonresource', 'limit',
                                 'old-block', 'expired-block', 'overbudget-block', 'repeat'])
def test_stale_or_invalid_competition_must_not_break_the_active_lease(bad):
    p = Plant()
    first = p.start(chunk_id=2)
    p.advance(20)
    msg = message(p.wall, [0, 0], source='other', priority=90)
    patch = {'priority': dict(priority=49), 'stale': dict(stamp_ms=p.wall.now - 101),
             'oversized-ttl': dict(stamp_ms=p.wall.now - 201, ttl_ms=10000), 'future': dict(stamp_ms=p.wall.now + 1),
             'nonresource': dict(mode='twist'), 'limit': dict(values=[2, 0])}
    if bad in ('old-block', 'repeat'):
        msg = first | (dict(chunk_id=1) if bad == 'old-block' else {})
    elif bad in ('expired-block', 'overbudget-block'):
        msg = p.step(chunk_id=3, seq=3, chunk_deadline_ms=p.wall.now + (0 if bad == 'expired-block' else 401))
    else:
        msg |= patch[bad]
    assert not p.sink.submit(msg).applied and not p.holds
    assert p.sink.submit(p.more(first)).sync_token is not None


@pytest.mark.parametrize('trigger', ['winner', 'wrong-chunk', 'regressed-chunk', 'new-generation',
                                     'local-cancel', 'holder-change', 'force-torque'])
def test_protection_closes_lease_immediately_but_only_still_feedback_closes_receipt(trigger):
    p = Plant(sync_descriptor() | {'force_torque': [1.0]})
    first = p.start(chunk_id=2 if trigger == 'regressed-chunk' else 1)
    p.advance(10)
    if trigger == 'holder-change':
        assert p.sink.sync_feedback(p.state(holder='teleop')) is None
    elif trigger == 'local-cancel':
        assert p.sink.invalidate_sync('vla', 'run1', 1, 'paused')
    elif trigger == 'force-torque':
        assert p.sink.force_torque([1.1]).verdict is Verdict.ABORTED
    else:
        msg = {'winner': message(p.wall, [0, 0], source='other', priority=90),
               'wrong-chunk': p.step(chunk_id=2, seq=2), 'regressed-chunk': p.step(chunk_id=1, seq=2),
               'new-generation': p.step(generation=2)}[trigger]
        assert p.sink.submit(msg).verdict is Verdict.ABORTED
    assert not p.sink.submit(p.more(first)).applied
    assert not p.sink.submit(p.step(session_id='run2')).applied
    assert len(p.applied) == 1
    receipt = p.held()
    assert receipt['chunk_id'] == first['chunk_id'] and receipt['generation'] == 1 and receipt['reason']
    if trigger == 'local-cancel':
        assert not p.sink.submit(p.step(chunk_id=2, seq=3)).applied
        assert p.sink.submit(p.step(generation=2)).applied
    if trigger == 'force-torque':
        assert p.sink.aborted                    # physical receipt does not clear F/T latch


def test_cancel_before_first_message_invalidates_that_generation():
    p = Plant()
    assert not p.sink.invalidate_sync('vla', 'run1', 2)
    assert p.sink.sync_feedback(p.state())
    assert not p.sink.submit(p.step(generation=1)).applied
    assert not p.sink.submit(p.step(generation=2)).applied
    assert p.sink.submit(p.step(generation=3)).applied


def test_progress_after_all_steps_cannot_extend_monotonic_deadline_under_wall_rollback():
    p = Plant()
    first = p.start()
    p.advance(40)
    token = p.sink.submit(p.more(first)).sync_token
    p.advance(80, wall=1)                    # clock moved backwards relative to elapsed time
    for _ in range(4):
        status = p.sink.sync_feedback(p.state(stationary=False), token=token, progress=True)
        assert status is not None and status['ready'] is False
        assert not p.holds and p.sink.tick() is None
        p.advance(80, wall=1)
    assert p.wall.now < first['chunk_deadline_ms'] and p.mono.now > 400
    assert p.sink.tick().verdict is Verdict.ABORTED
    assert p.sink.sync_feedback(p.state(), token=token, completed=True) is None
    assert 'deadline' in p.held()['reason']


def test_plain_and_replayed_feedback_cannot_feed_watchdog():
    p = Plant()
    first = p.start()
    p.advance(10)
    token = p.sink.submit(p.more(first)).sync_token
    p.advance(60)
    sample = p.state(stationary=False)
    assert p.sink.sync_feedback(sample, token=token, progress=True)
    p.advance(100)
    assert p.sink.sync_feedback(sample, token=token, progress=True) is None
    assert p.sink.sync_feedback(p.state(stationary=False))
    p.advance(100, wall=1)
    assert 'watchdog' in p.sink.tick().reason
    assert p.sink.sync_feedback(p.state(), token=token, completed=True) is None
    assert 'watchdog' in p.held()['reason']


def test_first_sync_watchdog_requests_hold_once_with_only_on_abort():
    p = Plant()
    p.sink = ControlSink(sync_descriptor(chunk_deadline_ms=5000), p.apply, clock=p.mono,
                         wall_clock=p.wall, on_abort=lambda: p.holds.append(p.mono.now), escalate_after=2)
    first = p.start()
    p.advance(199)
    assert p.sink.tick() is None and not p.holds
    p.advance(1)
    assert 'watchdog' in p.sink.tick().reason and p.holds == [200]
    token = p.sink.sync_abort_token
    for _ in range(6):
        p.advance(200)
        assert p.sink.tick() is None
        assert p.sink.sync_abort_token is token and not p.sink.submit(p.more(first)).applied
    assert p.holds == [200] and 'watchdog' in p.held()['reason']


def test_each_step_has_local_ttl_even_within_deadline_and_fresh_measurements():
    p = Plant(sync_descriptor(chunk_deadline_ms=600))
    first = p.start()
    p.advance(120)
    assert p.sink.sync_feedback(p.state(stationary=False))
    assert not p.sink.submit(p.more(first, stamp_ms=p.wall.now - 101)).applied
    assert p.sink.submit(p.more(first)).applied
    p = Plant(sync_descriptor(chunk_deadline_ms=600))
    p.advance(201)
    assert p.sink.sync_feedback(p.state())
    assert not p.sink.submit(p.step(stamp_ms=p.wall.now - 201, obs_stamp_ms=p.wall.now - 201,
                                    ttl_ms=10000)).applied


def test_sync_motion_uses_step_clamp_and_monotonic_speed_check():
    raw = sync_descriptor()
    raw['rate']['max_hz'] = 50
    p = Plant(raw)
    assert p.sink.sync_feedback(p.state())
    first = p.step(values=[0.3, 0.0])
    assert p.sink.submit(first).verdict is Verdict.CLAMPED
    assert p.applied == [(0.1, 0.0)]          # clamped relative to independently measured start
    p.advance(2)
    out = p.sink.submit(p.more(first, values=[0.2, 0.0]))
    assert out.verdict is Verdict.REJECTED and 'would move' in out.reason
    assert len(p.applied) == 1
    assert 'would move' in p.held()['reason']


def buffered_descriptor():
    raw = sync_descriptor()
    raw['rate'].update(max_hz=14, expected_hz=14)
    raw['limits'].update(max_velocity=[1.45] * 2, max_delta_per_step=[.2] * 2)
    return raw


@pytest.mark.parametrize('buffered', [False, True])
def test_sync_buffering_uses_nominal_period_not_packet_spacing(buffered):
    options = {'sync_buffered': True} if buffered else {}  # Omission is the streaming default.
    p = Plant(buffered_descriptor(), **options)
    first = p.start(chunk=dict(index=0, size=3), values=[.06, 0.])
    p.advance(58)
    second = p.more(first, values=[.16, 0.])
    outcome = p.sink.submit(second)
    if not buffered:
        assert outcome.verdict is Verdict.REJECTED and 'would move' in outcome.reason
        assert p.applied == [(.06, 0.)]
        return
    assert outcome.applied and outcome.sync_token is None
    p.advance(2)
    final = p.more(second, chunk=dict(index=2, size=3), values=[.26, 0.])
    assert p.sink.submit(final).sync_token is not None
    assert p.applied == [(.06, 0.), (.16, 0.), (.26, 0.)]
    assert p.sink.drain_receipts() == []


@pytest.mark.parametrize(('case', 'value', 'reason'), [
    ('position-limit', 2., 'outside'),
    ('nominal-speed', .17, 'would move'),
    ('monotonic-rollback', .07, 'monotonic'),
])
def test_buffered_steps_still_reject_unsafe_inputs(case, value, reason):
    p = Plant(buffered_descriptor(), sync_buffered=True)
    p.advance(10)
    first = p.start(values=[.06, 0.])
    p.advance(-1 if case == 'monotonic-rollback' else 100, wall=58)
    outcome = p.sink.submit(p.more(first, values=[value, 0.]))
    assert outcome.verdict is Verdict.REJECTED and reason in outcome.reason
    assert p.applied == [(.06, 0.)]
    assert outcome.sync_token is None and p.holds


def test_failed_apply_cannot_create_completion_token():
    def fail(*_):
        raise RuntimeError('controller cannot say whether it applied')
    p = Plant(apply=fail)
    assert p.sink.sync_feedback(p.state())
    out = p.sink.submit(p.step(chunk=dict(index=0, size=1)))
    assert out.verdict is Verdict.ABORTED and out.sync_token is None
    assert p.held()['reason'] == 'sync apply failed'


def test_continuous_cannot_borrow_increased_age_on_sync_capable_sink():
    p = Plant()
    p.advance(600)
    assert not p.sink.submit(message(p.wall, [0.0, 0.0], obs_stamp_ms=p.wall.now - 301)).applied
    assert p.sink.submit(message(p.wall, [0.0, 0.0], obs_stamp_ms=p.wall.now - 300)).applied


def test_sync_respects_strict_upstream_freshness_and_caps_output_lease():
    p = Plant(max_ttl_ms=100, require_observation=True, require_live_lease=True,
              future_tolerance_ms=25, min_stamp_ms=1_780_000_000_000)
    p.advance(100)
    assert p.sink.sync_feedback(p.state())
    for invalid in (dict(ttl_ms=101), dict(obs_stamp_ms=None), dict(stamp_ms=p.wall.now + 1),
                    dict(stamp_ms=p.wall.now - 101, obs_stamp_ms=p.wall.now - 101),
                    dict(stamp_ms=p.wall.now - 100, obs_stamp_ms=p.wall.now - 100)):
        outcome = p.sink.submit(p.step(**invalid))
        assert not outcome.applied and outcome.expires_at_ms is None
    first = p.step(chunk_deadline_ms=p.wall.now + 70, obs_stamp_ms=p.wall.now - 490)
    outcome = p.sink.submit(first)
    assert outcome.applied and outcome.expires_at_ms == 110  # remaining first observation budget
    p.advance(20)
    final = p.sink.submit(p.more(first))  # matching step may use that frozen observation
    assert final.sync_token is not None and final.expires_at_ms == 170  # block deadline limits this step


def test_upstream_rebase_and_reconfigure_cannot_certify_sync_measurement_or_release():
    p = Plant()
    p.sink.rebase(p.measured)
    assert not p.sink.submit(p.step()).applied  # a slew baseline is not measured-ready feedback
    first = p.start()
    p.advance(20)
    final = p.sink.submit(p.more(first))
    assert final.sync_token is not None
    changed = sync_descriptor()
    changed['limits']['upper'] = [0.2, 0.2]
    with pytest.raises(ValueError, match='physical termination'):
        p.sink.reconfigure(changed)
    p.advance(150)
    p.sink.rebase(p.measured)
    assert p.sink.drain_receipts() == [] and not p.holds
    p.advance(50)
    assert 'watchdog' in p.sink.tick().reason  # rebase did not renew the watchdog or the block
    assert p.held()['status'] == 'aborted'
    p.sink.reconfigure(changed)
    assert not p.sink.submit(p.step(chunk_id=2, seq=3)).applied  # revalidate measured state under new limits
    p.advance(1)
    assert p.sink.sync_feedback(p.state())
    assert not p.sink.submit(p.step()).applied  # reconfigure also preserves the epoch
    assert p.sink.submit(p.step(chunk_id=2, seq=3)).applied
