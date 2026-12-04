"""Bounding-box areas reach the model without changing existing observations."""
import copy
import math
import time

import pytest

def detection(value):
    from franka.fr3.pick_place.inputs import detection as parse
    return parse(value)


def payload(box=None):
    obj = dict(name='orange', position=[.12345, -.23456], confidence=.62)
    if box is not None:
        obj['bbox'] = box
    return dict(timestamp=time.time(), objects=[obj])


def test_raw_vop_xyxy_area_is_preserved_without_mutating_the_message():
    raw = payload([100.5, 20., 180.5, 80.])
    before = copy.deepcopy(raw)
    result = detection(raw)['objects'][0]
    assert result == dict(name='orange', position=[.12345, -.23456],
                          confidence=.62, bbox_area_px2=4800.)
    assert raw == before


@pytest.mark.parametrize('box', [None, [], [1, 2, 3], [4, 2, 1, 6],
                                 [1, 2, 1, 6], [-1, 2, 3, 6],
                                 [1, 2, math.nan, 6], [1, 2, math.inf, 6],
                                 [True, 2, 3, 6], ['1', 2, 3, 6],
                                 [0., 0., 1e308, 1e308]])
def test_unavailable_or_invalid_box_does_not_break_legacy_detections(box):
    raw = payload(box)
    raw['objects'][0]['bbox_area_px2'] = 999  # Not an authoritative measurement.
    result = detection(raw)['objects'][0]
    assert result == dict(name='orange', position=[.12345, -.23456], confidence=.62)


@pytest.fixture
def case():
    import test_franka_pick_execution as execution_fixtures
    fixture = execution_fixtures.PickExecutionTests(methodName='runTest')
    try:
        fixture.setUp()
        yield fixture
    finally:
        fixture.doCleanups()


def test_area_reaches_public_observe_without_changing_order_or_config(case):
    case.arm.snapshot.side_effect = case.state
    config_before = copy.deepcopy(case.card.config)
    original_snapshot = case.card.inputs.snapshot

    def snapshot(*args):
        value = original_snapshot(*args)
        raw = payload([100, 20, 180, 80])
        raw['objects'].append(dict(name='sports ball', position=[.12345, -.23456],
                                   confidence=.19, bbox=[100, 20, 180, 80]))
        raw['objects'].append(dict(name='orange', position=[-.2, .3], confidence=.5))
        value['objects'] = detection(raw)['objects']
        return value

    case.card.inputs.snapshot = snapshot
    reply = case.card.dispatch('observe', dict(confirm_motion=True))
    assert reply['state'] == 'completed', reply
    assert reply['result']['objects'] == [
        dict(name='orange', position=[.123, -.235], confidence=.62, bbox_area_px2=4800),
        dict(name='sports ball', position=[.123, -.235], confidence=.19, bbox_area_px2=4800),
        dict(name='orange', position=[-.2, .3], confidence=.5),
    ]
    assert case.card.observation['result']['objects'][0]['bbox_area_px2'] == 4800
    assert case.card.config == config_before


def test_missing_box_keeps_the_previous_public_contract(case):
    case.arm.snapshot.side_effect = case.state
    reply = case.card.dispatch('observe', dict(confirm_motion=True))
    assert reply['state'] == 'completed', reply
    assert reply['result'] == dict(objects=[dict(name='orange', position=[.1, .2], confidence=.8)])
