"""Public yaw admission is [-180, 90], independent of internal FK coverage."""
import _point_test_helpers
import math
import threading
from types import SimpleNamespace

import pytest

from directional_pointing import DirectionalPointing


class Backend:
    def __init__(self, yaw_limits=(-180., 180.)):
        # A deployed legacy config may still request +180. Public schema and
        # admission must enforce the new upper bound before calling this backend.
        self.config = {'solver_mode': 'bounded_ik', 'yaw_limits_deg': list(yaw_limits)}
        self.kinematics = SimpleNamespace(
            solver_mode='bounded_ik', angular_tolerance_deg=5.,
            yaw_limits_deg=yaw_limits, pitch_limits_deg=(-90., 90.),
            evaluate=lambda q,goal: {'direction': list(goal), 'angular_error_deg': 0.})
        self.plans = []
        self.claims = []

    def plan(self, direction, hold):
        self.plans.append((list(direction), hold))
        return {'start_q_rad': [0.]*5, 'target_q_rad': [.1]*5,
                'planned_direction': list(direction)}

    def execute(self, target, hold, stop, observe, *, planned_start_q5, target_direction=None):
        self.claims.append(list(target))  # Synthetic sentinel only; no actuator.
        observe('holding', list(target))
        observe('returning', None)
        observe('releasing', None)
        return {'arrival_diagnostics': {'hold_completed': True, 'hold_elapsed_s': hold},
                'motion_outcome': {'pointing_completed': True, 'return_completed': True,
                                   'handback_completed': True}}


def test_legacy_full_sphere_config_is_capped_in_public_schema():
    backend = Backend()
    card = DirectionalPointing(backend)
    schema = card.get_tool()['inputSchema']['properties']
    assert (schema['yaw_deg']['minimum'], schema['yaw_deg']['maximum']) == (-180., 90.)
    assert (schema['pitch_deg']['minimum'], schema['pitch_deg']['maximum']) == (-90., 90.)
    # FK/IK's physical domain remains untouched by the public API cap.
    assert backend.kinematics.yaw_limits_deg == (-180., 180.)
    assert backend.config['yaw_limits_deg'] == [-180., 180.]


@pytest.mark.parametrize('yaw', [-180., 90.])
@pytest.mark.parametrize('pitch', [-90., 0., 90.])
def test_public_yaw_endpoints_are_inclusive_and_preserve_direction(yaw, pitch):
    backend = Backend()
    done = threading.Event()
    notices = []
    def notify(ident, state, result, **kwargs):
        notices.append((ident,state,result))
        done.set()
    card = DirectionalPointing(backend, notify)
    try:
        ticket = card.dispatch('point', {'yaw_deg': yaw, 'pitch_deg': pitch, 'hold_s': 1.})
        assert ticket['state'] == 'accepted'
        assert done.wait(2.)
        assert notices[0][0] == ticket['action_id'] and notices[0][1] == 'completed'
        y,p = math.radians(yaw),math.radians(pitch)
        expected = [math.cos(p)*math.cos(y),math.cos(p)*math.sin(y),math.sin(p)]
        assert backend.plans[0][0] == pytest.approx(expected)
        assert len(backend.plans) == len(backend.claims) == 1
    finally:
        card.stop()


@pytest.mark.parametrize('yaw', [-180.0001, 90.0001, 135., 180.])
@pytest.mark.parametrize('pitch', [-90., 0., 90.])
def test_outside_yaw_is_rejected_before_plan_or_claim_even_at_vertical_pitch(yaw, pitch):
    backend = Backend()
    card = DirectionalPointing(backend)
    result = card.dispatch('point', {'yaw_deg': yaw, 'pitch_deg': pitch, 'hold_s': 1.})
    assert 'error' in result and 'yaw' in result['error']
    assert result['failure_phase'] == 'planning'
    assert 'action_id' not in result
    assert not backend.plans and not backend.claims


@pytest.mark.parametrize('yaw,accepted', [(-40., True), (30., True), (-40.0001, False), (30.0001, False)])
def test_configured_narrower_yaw_range_is_advertised_and_checked_before_plan(yaw, accepted):
    backend = Backend((-40.,30.))
    card = DirectionalPointing(backend)
    schema = card.get_tool()['inputSchema']['properties']['yaw_deg']
    assert (schema['minimum'],schema['maximum']) == (-40.,30.)
    if accepted:
        card._plan({'yaw_deg':yaw,'pitch_deg':0.},1.)
        assert len(backend.plans) == 1
    else:
        result = card.dispatch('point', {'yaw_deg':yaw,'pitch_deg':0.,'hold_s':1.})
        assert 'error' in result and 'yaw' in result['error']
        assert 'action_id' not in result
        assert not backend.plans
    assert not backend.claims
