"""Bidirectional request/response channel between the Q5 host and teleop child.

The host process stays on the vendor graph (Domain 211/CycloneDDS) while the
teleop stack must live on Domain 42/FastDDS. Multiprocessing queues carry two
things: card actions down to the child, and the small set of requests the child
cannot answer locally (command write, lease, joint sample, FSM sample) up to the
host. Latest samples are pushed, so the 100 Hz control loop never waits on an
RPC for feedback.
"""

from __future__ import annotations

import copy
import queue
import threading

PUSH = 'push'
REPLY = 'reply_to'


class RpcEndpoint:
    def __init__(self, inbox, outbox, name, push_inbox=None):
        self.inbox, self.outbox, self.name = inbox, outbox, name
        self._lock = threading.Lock()
        self._pending = {}
        self._pushed = {}
        self._pushed_lock = threading.Lock()
        self._handler = None
        self._serial = 0
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._run, name=f'q5-teleop-rpc-{name}',
                                       daemon=True)
        self.thread.start()
        # Samples travel on their own bounded queue: a slow child must be able
        # to drop stale feedback without ever delaying a card command.
        self.push_thread = None
        if push_inbox is not None:
            self.push_thread = threading.Thread(
                target=self._run_pushes, args=(push_inbox,),
                name=f'q5-teleop-push-{name}', daemon=True)
            self.push_thread.start()

    def serve(self, handler):
        self._handler = handler

    def call(self, op, args=None, *, timeout=5.0):
        if self.closed.is_set():
            raise RuntimeError('teleop_rpc_closed')
        with self._lock:
            self._serial += 1
            ident = self._serial
            event = threading.Event()
            self._pending[ident] = [event, None]
        try:
            self.outbox.put({'id': ident, 'op': op, 'args': args or {}},
                            timeout=timeout)
        except queue.Full as exc:
            with self._lock:
                self._pending.pop(ident, None)
            raise TimeoutError(f'teleop_rpc_congested:{op}') from exc
        except (OSError, ValueError) as exc:
            with self._lock:
                self._pending.pop(ident, None)
            raise RuntimeError('teleop_rpc_unavailable') from exc
        if not event.wait(timeout):
            with self._lock:
                self._pending.pop(ident, None)
            raise TimeoutError(f'teleop_rpc_timeout:{op}')
        with self._lock:
            _, value = self._pending.pop(ident)
        if isinstance(value, dict) and set(value) == {'__error__'}:
            raise RuntimeError(value['__error__'])
        return value

    def pushed(self, name):
        with self._pushed_lock:
            value = self._pushed.get(name)
        return copy.deepcopy(value) if value is not None else None

    def _run(self):
        while not self.closed.is_set():
            try:
                message = self.inbox.get(timeout=0.2)
            except queue.Empty:
                continue
            except (EOFError, OSError):
                break
            if not isinstance(message, dict):
                continue
            if PUSH in message:
                with self._pushed_lock:
                    self._pushed[message[PUSH]] = message.get('value')
                continue
            if REPLY in message:
                with self._lock:
                    entry = self._pending.get(message[REPLY])
                    if entry is not None:
                        entry[1] = message.get('value')
                if entry is not None:
                    entry[0].set()
                continue
            ident, op = message.get('id'), message.get('op')
            args = message.get('args') or {}
            try:
                value = self._handler(op, args) if self._handler else {
                    '__error__': 'teleop_rpc_no_handler'}
            except Exception as exc:  # a handler failure must not kill the lane
                value = {'__error__': f'{type(exc).__name__}: {exc}'}
            try:
                self.outbox.put({REPLY: ident, 'value': value}, timeout=0.5)
            except queue.Full:
                continue
            except (OSError, ValueError):
                break

    def _run_pushes(self, push_inbox):
        while not self.closed.is_set():
            try:
                message = push_inbox.get(timeout=0.2)
            except queue.Empty:
                continue
            except (EOFError, OSError):
                break
            if not isinstance(message, dict):
                continue
            name = message.get(PUSH)
            if name is not None:
                with self._pushed_lock:
                    self._pushed[name] = message.get('value')

    def close(self):
        self.closed.set()
        self.thread.join(0.5)
        if self.push_thread is not None:
            self.push_thread.join(0.5)
