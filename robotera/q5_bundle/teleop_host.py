"""Host-side teleop card: proxies the Domain-42 child into the Q5 MCP server.

The card name is still ``teleop_control`` and its tool schema is produced by the
child, so Canvas sees exactly the G1 card. This module only owns process
lifecycle, the vendor-facing command router and the 100 Hz sample push.
"""

from __future__ import annotations

import math
import multiprocessing as mp
import queue
import threading
import time

from motion.ik import ARM_JOINT_NAMES
from teleop_child import run as child_run
from teleop_rpc import RpcEndpoint

CARD = 'teleop_control'
OWNER = 'teleop_control'
SAMPLE_PERIOD_S = 0.01


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        from body_command import get_router

        self._client = client
        self._router = get_router(client, executor)
        self._closed = threading.Event()
        self._stopping = False
        self._context = mp.get_context('spawn')
        self._down = self._context.Queue(maxsize=256)
        self._up = self._context.Queue(maxsize=256)
        self._push_q = self._context.Queue(maxsize=2)
        self._rpc = RpcEndpoint(self._up, self._down, 'host')
        self._rpc.serve(self._serve)
        self._process = self._context.Process(
            target=child_run,
            args=(self._down, self._up, self._push_q, dict(plugin_config), namespace),
            name='q5-teleop-child', daemon=True)
        self._process.start()
        self._pusher = threading.Thread(target=self._push, name='q5-teleop-samples',
                                        daemon=True)
        self._pusher.start()
        # The child builds the session objects before answering; this is the
        # only start-up wait, and it does not touch the robot. A failed child
        # must not leak a process and must not block bundle start for 20 s.
        try:
            self._tool = self._rpc.call('tool', {}, timeout=10.0)
        except Exception:
            self._closed.set()
            self._rpc.close()
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(2.0)
            self._pusher.join(0.5)
            raise
        self._tool['name'] = CARD

    # ── card surface ──────────────────────────────────────────────────────

    def get_tool(self):
        return self._tool

    def start(self):
        return {'state': 'running'}

    def dispatch(self, action, args):
        try:
            return self._rpc.call('dispatch', {'action': action, 'args': args}, timeout=30.0)
        except TimeoutError:
            return {'state': 'error', 'code': 'teleop_child_timeout',
                    'error': 'teleop child did not answer'}
        except RuntimeError as exc:
            return {'state': 'error', 'code': str(exc), 'error': str(exc)}

    def stop(self):
        if self._stopping:
            return {'state': 'idle'}
        self._stopping = True
        # Keep pushing samples while the child hands control back: the release
        # path needs fresh joint feedback, and a stuck handback must time out
        # rather than be reported as released.
        try:
            self._rpc.call('shutdown', {}, timeout=3.0)
        except (TimeoutError, RuntimeError):
            pass
        process = self._process
        if process is not None:
            process.join(12.0)
            if process.is_alive():
                process.terminate()
                process.join(2.0)
        self._closed.set()
        self._rpc.close()
        self._pusher.join(1.0)
        return {'state': 'idle'}

    # ── host services for the child ───────────────────────────────────────

    def _serve(self, op, args):
        if op == 'publish':
            positions = args.get('positions')
            if not isinstance(positions, dict) or set(positions) != set(ARM_JOINT_NAMES):
                raise ValueError('invalid_joint_frame')
            if any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in positions.values()):
                raise ValueError('invalid_joint_frame')
            return self._router.publish({name: float(positions[name])
                                         for name in ARM_JOINT_NAMES}) is True
        if op == 'acquire':
            return self._router.acquire(args.get('owner') or OWNER) is True
        if op == 'release':
            self._router.release(args.get('owner') or OWNER)
            return True
        if op == 'sample':
            return self._client.snapshot()
        if op == 'fsm':
            return self._client.sensor_snapshot('robot_status')
        raise ValueError(f'unknown_host_action:{op}')

    @staticmethod
    def _put_latest(target, value):
        """Keep only the newest sample; never let feedback delay a command."""
        try:
            target.put_nowait(value)
        except queue.Full:
            try:
                target.get_nowait()
            except queue.Empty:
                pass
            try:
                target.put_nowait(value)
            except queue.Full:
                pass

    def _push(self):
        while not self._closed.is_set():
            started = time.monotonic()
            try:
                sample = self._client.snapshot()
                fsm = self._client.sensor_snapshot('robot_status')
            except Exception:
                sample, fsm = None, None
            for name, value in (('sample', sample), ('fsm', fsm)):
                if value is None:
                    continue
                self._put_latest(self._push_q, {'push': name, 'value': value})
            self._closed.wait(max(0.0, SAMPLE_PERIOD_S - (time.monotonic() - started)))


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
