import threading
import time
from unittest.mock import Mock

import pytest

from deep_robotics.s10_pro.tag_velocity import TagVelocity


def test_lost_commands_stop_and_cannot_resume():
    event = threading.Event()
    port = Mock()
    port.stop.side_effect = event.set
    port.send_until.return_value = True
    io = TagVelocity(None, port)
    io.twist(.18, .32, .2)
    v, w, deadline = port.send_until.call_args.args
    assert v <= .01001 and w <= .051
    assert event.wait(.6)
    assert time.monotonic() >= deadline
    with pytest.raises(RuntimeError):
        io.twist(.1, 0, .2)
    port.send_until.assert_called_once()


def test_refusal_stops():
    port = Mock()
    port.send_until.return_value = False
    with pytest.raises(RuntimeError):
        TagVelocity(None, port).twist(.1, 0, .2)
    port.stop.assert_called_once()


def test_blocked_send_does_not_block_expiry():
    stopped = threading.Event()
    release = threading.Event()
    port = Mock()
    port.stop.side_effect = stopped.set
    port.send_until.side_effect = lambda *_: release.wait(2)
    io = TagVelocity(None, port)
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(io.twist, .075, 0, .2)
        try:
            assert stopped.wait(.8)
            assert not pending.done()
        finally:
            release.set()
        with pytest.raises(TimeoutError):
            pending.result()
    port.stop.assert_called_once()
    with pytest.raises(RuntimeError):
        io.twist(.075, 0, .2)
