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
    down, up = context.Queue(), context.Queue()
    host = RpcEndpoint(up, down, 'host')
    child = RpcEndpoint(down, up, 'child')
    return host, child


def test_request_reply_and_error_mapping():
    host, child = make_pair()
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


def test_pushes_are_latest_wins():
    host, child = make_pair()
    try:
        for value in (1, 2, 3):
            host.outbox.put({'push': 'sample', 'value': {'n': value}})
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and child.pushed('sample') != {'n': 3}:
            time.sleep(0.01)
        assert child.pushed('sample') == {'n': 3}
    finally:
        host.close()
        child.close()


def test_closed_endpoint_refuses_calls():
    host, child = make_pair()
    host.close()
    try:
        host.call('echo', {})
    except RuntimeError as exc:
        assert 'closed' in str(exc)
    else:
        raise AssertionError('closed endpoint accepted a call')
    child.close()
