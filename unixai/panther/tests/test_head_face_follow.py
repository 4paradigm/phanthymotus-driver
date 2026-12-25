import math
import queue
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from test_head_gesture import _make_device, _fake_ros_modules, plugins, device_module
from head_face_follow import choose, people, step


def test_vop_gate_and_face_center():
    data = dict(timestamp=10, latency_ms=50, objects=[dict(
        name='person', confidence=.9, bbox=[100, 10, 400, 470])])
    stamp, boxes = people(data, 10.1)
    assert stamp == 9.95
    assert choose(boxes, [(120, 40, 80, 80)], None) == pytest.approx((-.5, -2/3))
    assert choose(boxes, [(120, 350, 80, 80)], None) is None
    assert choose(boxes, [(250, 100, 40, 40), (350, 100, 40, 40)], None) is None
    with pytest.raises(ValueError):
        people(data, 10.42)


def test_limits_and_deadband():
    limits = [(-.1, .1), (-.1, .1)]
    assert step((.04, -.05), [0, 0], [0, 0], limits, .2, .05) == [0, 0]
    assert step((1, 1), [-.099, .099], [-.099, .099], limits, .2, .05) == [-.1, .1]
    with pytest.raises(RuntimeError):
        step((1, 1), [math.nan, 0], [0, 0], limits, .2, .05)


@pytest.mark.parametrize('x, direction', [(-.35, 1), (.35, -1)])
def test_horizontal_follow_at_high_speed(x, direction):
    limits = [(math.radians(-19.94), math.radians(84.9)), (-.3, 1.4)]
    q = [0., .12]
    for i in range(5):
        q = step((x, 0), q, q, limits, math.radians(20), .05)
        assert q == pytest.approx([direction * math.radians(i + 1), .12])
    q = [limits[0][direction > 0], 0.]
    yaw, pitch = step((x, .7), q, q, limits, math.radians(20), .05)
    assert yaw == q[0] and pitch > 0


def test_follow_without_head_card():
    dev, published = _make_device()
    card, = plugins.build_plugins({'plugins': {'head_face_follow': {'enabled': True}}}, 'unixai_panther', dev)
    with pytest.raises(ValueError):
        card.dispatch('follow', {'input_topic': '/other/objects'})
    assert card.dispatch('start', {'input_topic': '/unixai_panther/panther/camera/rgb/objects'})['input_connected']
    with patch.object(card, 'track', lambda job, rate: job['stop'].wait(3)), patch.object(device_module, '_notify_completion') as notify:
        result = card.dispatch('follow', {})
        assert card.dispatch('info', {})['speed_deg_s'] == dev._cfg['plugins']['head']['high_speed_deg_s']
        card.response_sent(result['action_id'])
        assert card.dispatch('pause', {})['stopped']
        notify.assert_called_once_with(result['action_id'], 'cancelled', {'action': 'follow'}, 'head_face_follow')


@pytest.mark.parametrize('stale', [False, True])
def test_tracking_feedback(stale):
    dev, published = _make_device()
    card, = plugins.build_plugins({'plugins': {'head_face_follow': {'enabled': True}}}, 'unixai_panther', dev)
    if stale:
        dev._cache['joints'] = (dev._cache['joints'][0], time.monotonic() - 10)
    frames = queue.Queue()
    ticks = iter(range(5))

    def wait(dt):
        i = next(ticks)
        frames.put((time.time() - .1 + i * .01, (-.6, -.7) if i < 2 else None))
        return i == 4

    with patch.dict(sys.modules, _fake_ros_modules()):
        if stale:
            with pytest.raises(RuntimeError, match='fresh /joint_states'):
                card.control(dict(speed_deg_s=10, stop=SimpleNamespace(wait=wait)), 20, frames,
                             SimpleNamespace(is_alive=lambda: True))
            assert not published
            return
        card.control(dict(speed_deg_s=10, stop=SimpleNamespace(wait=wait, is_set=lambda: False)), 20, frames,
                     SimpleNamespace(is_alive=lambda: True))
    assert len(published) == 1
    assert published[0] == pytest.approx([math.radians(.5), -math.radians(.5)])
    dev._head_active = {'action': 'look'}
    assert card.dispatch('pause', {})['state'] == 'idle'
    assert dev._head_active['action'] == 'look'
