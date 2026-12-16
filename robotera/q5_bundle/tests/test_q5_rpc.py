"""Offline tests for the teleop RPC lane (no ROS, no child process)."""

from __future__ import annotations

import multiprocessing as mp
import sys
import time
from pathlib import Path

BUNDLE = Path(__file__).resolve().parents[1]
if str(BUNDLE) not in sys.path:
    sys.path.insert(0, str(BUNDLE))

from teleop_rpc import RpcEndpoint  # noqa: E402


def make_pair():
    context = mp.get_context('spawn')
    down, up, push = context.Queue(), context.Queue(), context.Queue(maxsize=4)
    host = RpcEndpoint(up, down, 'host')
    child = RpcEndpoint(down, up, 'child', push_inbox=push)
    return host, child, push


def test_request_reply_and_error_mapping():
    host, child, _ = make_pair()

    def handler(op, args):
        if op == 'boom':
            raise ValueError('bad')
        return {'echo': args.get('value')}

    child.serve(handler)
    try:
        assert host.call('echo', {'value': 7}) == {'echo': 7}
        try:
            host.call('boom', {})
        except RuntimeError as exc:
            assert 'bad' in str(exc)
        else:
            raise AssertionError('error was not surfaced')
    finally:
        host.close()
        child.close()


def test_pushes_use_their_own_lane_and_keep_the_latest():
    host, child, push = make_pair()
    try:
        for value in (1, 2, 3):
            try:
                push.put_nowait({'push': 'sample', 'value': {'n': value}})
            except Exception:
                pass
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and child.pushed('sample') != {'n': 3}:
            time.sleep(0.01)
        assert child.pushed('sample') == {'n': 3}

        # A saturated push lane must not affect a command.
        child.serve(lambda op, args: {'ok': True})
        assert host.call('echo', {}) == {'ok': True}
    finally:
        host.close()
        child.close()


def test_closed_endpoint_refuses_calls():
    host, child, _ = make_pair()
    host.close()
    try:
        host.call('echo', {})
    except RuntimeError as exc:
        assert 'closed' in str(exc)
    else:
        raise AssertionError('closed endpoint accepted a call')
    child.close()
