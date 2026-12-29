"""Driver-owned DDS extension boundary; no robot or SDK participant created."""
from pathlib import Path
from queue import Queue, Empty
import sys
import threading
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_adapter import FeedbackSubscriber


@pytest.mark.parametrize('initial, expected', [(.005, [.0005]), (.0005, []), (.0002, [])])
def test_g1_scheduling_caps_long_intervals_at_half_a_sample(monkeypatch, initial, expected):
    from sdk_adapter import configure_feedback_scheduling
    monkeypatch.delenv('G1_FEEDBACK_SCHEDULING', raising=False)
    writes = []
    monkeypatch.setattr(sys, 'getswitchinterval', lambda: initial)
    monkeypatch.setattr(sys, 'setswitchinterval', writes.append)
    configure_feedback_scheduling()
    assert writes == expected


def test_feedback_scheduling_can_keep_interpreter_defaults(monkeypatch):
    from sdk_adapter import configure_feedback_scheduling
    monkeypatch.setenv('G1_FEEDBACK_SCHEDULING', 'system')
    writes = []
    monkeypatch.setattr(sys, 'getswitchinterval', lambda: .005)
    monkeypatch.setattr(sys, 'setswitchinterval', writes.append)
    configure_feedback_scheduling()
    assert writes == []


@pytest.fixture
def factory(monkeypatch):
    opened = []
    class InvalidSample: pass
    class TransportError(Exception): pass
    monkeypatch.setitem(sys.modules, 'cyclonedds.core', SimpleNamespace(DDSException=TransportError))
    class Channel:
        fail = False
        close_fail = False
        def __init__(self, topic, dtype):
            self.topic, self.dtype = topic, dtype
            self.messages = Queue()
            self.closed = 0
            self.threads = []
            self.timeouts = []
            opened.append(self)
        def SetReader(self, qos, handler=None, queueLen=0):
            assert qos == ('keep-last', 1)
            assert handler is None and queueLen == 0
            if self.fail: raise RuntimeError('init_failed')
        def Read(self, timeout):
            assert not self.closed
            assert 0 < timeout <= .1
            self.threads.append(threading.current_thread())
            self.timeouts.append(timeout)
            try: value = self.messages.get(timeout=timeout)
            except Empty: return None
            if isinstance(value, Exception): raise value
            return value
        def CloseReader(self):
            self.closed += 1
            assert self.closed == 1, 'SDK close is not idempotent'
            assert all(not t.is_alive() for t in self.threads if t is not threading.current_thread())
            if self.close_fail: raise RuntimeError('close_failed')
    monkeypatch.setitem(sys.modules, 'unitree_sdk2py.core.channel', SimpleNamespace(
        ChannelFactory=lambda: SimpleNamespace(CreateChannel=Channel)))
    monkeypatch.setitem(sys.modules, 'cyclonedds.qos', SimpleNamespace(
        Qos=lambda policy: policy, Policy=SimpleNamespace(History=SimpleNamespace(
            KeepLast=lambda count: ('keep-last', count)))))
    monkeypatch.setitem(sys.modules, 'cyclonedds.internal', SimpleNamespace(InvalidSample=InvalidSample))
    return opened, Channel, InvalidSample


def test_lowstate_reuses_wait_on_its_own_thread_and_closes_before_channel(factory, monkeypatch):
    from low_state import LowStateSource

    opened, channel_type, invalid = factory
    monkeypatch.setitem(sys.modules, 'unitree_sdk2py.idl.unitree_hg.msg.dds_',
                        SimpleNamespace(LowState_=object))
    delivered = threading.Event()
    batches = []
    released = []
    source = LowStateSource()

    def stream(channel, timeout):
        assert timeout == .1
        batches.append(threading.current_thread())
        try:
            if len(batches) == 1:
                return  # Idle wait expires, then reopen.
            yield invalid()
            yield SimpleNamespace(tick=123)
            yield SimpleNamespace(tick=124)
            delivered.set()
            # A pending sample must not be handled after stop.
            source._closed.wait(2)
            yield SimpleNamespace(tick=125)
        finally:
            released.append(channel.closed)

    channel_type.IterRead = stream
    source.start()
    worker = source._thread
    try:
        assert delivered.wait(1)
        assert source.snapshot().source_tick == 124
        assert batches == [worker, worker]
    finally:
        source.stop()
    assert not worker.is_alive() and source.snapshot() is None
    assert released == [0, 0] and opened[0].closed == 1
    assert not opened[0].timeouts



def test_public_channel_qos_empty_invalid_and_restart(factory):
    opened, _, invalid = factory
    sub = FeedbackSubscriber('rt/lowstate', object)
    sub.Init(); sub.Init()
    assert len(opened) == 1 and sub._thread is None
    channel = opened[0]
    assert sub.Read(.001) is None
    channel.messages.put(invalid())
    assert sub.Read(.001) is None
    sample = object(); channel.messages.put(sample)
    assert sub.Read(.001) is sample
    for timeout in (None, 0, -1, .2, float('nan')):
        with pytest.raises(ValueError): sub.Read(timeout)
    sub.Close(); sub.Close()
    assert channel.closed == 1 and sub.Read() is None
    sub.Init()
    assert len(opened) == 2 and sub.Read(.001) is None
    sub.Close()


@pytest.mark.parametrize("broken", [False, True])
def test_bounded_fallback_warns_once_and_keeps_delivering(factory, caplog, broken):
    opened, channel_type, _ = factory
    if broken:
        channel_type.IterRead = 1
    sub = FeedbackSubscriber("rt/lowstate", object)
    done = threading.Event()
    got = []

    def handler(value):
        got.append(value)
        if len(got) == 2:
            done.set()

    sub.Init(handler)
    try:
        opened[0].messages.put(1)
        opened[0].messages.put(2)
        assert done.wait(1)
    finally:
        sub.Close()
    assert got == [1, 2]
    assert len([m for m in caplog.messages if "IterRead" in m and "rt/lowstate" in m]) == 1


def test_callback_close_waits_for_inflight_handler_and_drops_pending(factory):
    opened, _, invalid = factory
    entered, release, closed = threading.Event(), threading.Event(), threading.Event()
    values = []
    def handler(sample):
        values.append(sample)
        entered.set()
        assert release.wait(2)
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    sub.Init(handler)
    channel, worker = opened[0], sub._thread
    channel.messages.put(None); channel.messages.put(invalid()); channel.messages.put('first')
    assert entered.wait(1)
    channel.messages.put('pending')
    def close():
        sub.Close(); closed.set()
    closer = threading.Thread(target=close)
    closer.start()
    try:
        assert sub._closed.wait(1)
        assert not closed.is_set() and channel.closed == 0
    finally:
        release.set(); closer.join(2)
    assert closed.is_set() and not worker.is_alive()
    assert values == ['first'] and channel.closed == 1
    assert all(t is worker for t in channel.threads)
    sub.Close()
    sub.Init(lambda sample: values.append(sample))
    sub.Close()
    assert values == ['first']  # The old channel's pending sample is never replayed.


def test_stream_reuses_wait_across_samples_and_reopens_after_idle(factory):
    opened, channel_type, invalid = factory
    calls, released, values = [], [], []
    received = threading.Event()

    def stream(channel, timeout):
        assert timeout == .1
        calls.append(channel)
        try:
            if len(calls) == 1:
                return  # A timed-out generator must be replaced.
            while True:
                value = channel.Read(timeout)
                if value is None:
                    return
                yield value
        finally:
            assert not channel.closed
            released.append(channel)

    def receive(value):
        values.append(value)
        if value == 'second':
            received.set()

    channel_type.IterRead = stream
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    sub.Init(receive)
    channel = opened[0]
    try:
        for value in (invalid(), 'first', 'second'):
            channel.messages.put(value)
        assert received.wait(2)
    finally:
        sub.Close()
    assert values == ['first', 'second']
    assert len(calls) >= 2 and calls == released
    assert channel.closed == 1
    sub.Init(receive)
    sub.Close()
    assert opened[1].closed == 1 and calls == released


@pytest.mark.parametrize('failure', ['timeout', 'dds', 'closing', 'handler'])
def test_only_reader_transport_errors_reopen_the_stream(factory, failure, caplog):
    opened, channel_type, _ = factory
    entered, release, received = threading.Event(), threading.Event(), threading.Event()
    calls, seen = [], []

    def stream(channel, timeout):
        calls.append(timeout)
        if failure == 'dds' and len(calls) <= 3:
            raise sys.modules['cyclonedds.core'].DDSException('read failed')
        if len(calls) == 1:
            if failure == 'closing':
                entered.set()
                assert release.wait(2)
            if failure in ('timeout', 'closing'):
                raise TimeoutError()
        yield 'fresh'
        release.wait(2)

    def receive(value):
        seen.append(value)
        if failure == 'handler':
            raise TimeoutError('handler failed')
        received.set()

    channel_type.IterRead = stream
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    sub.Init(receive)
    worker = sub._thread
    closer = None
    try:
        if failure == 'handler':
            worker.join(1)
            assert not worker.is_alive()
        else:
            assert (entered if failure == 'closing' else received).wait(2)
            closer = threading.Thread(target=sub.Close)
            closer.start()
            assert sub._closed.wait(1)
    finally:
        release.set()
        if closer is not None:
            closer.join(2)
        sub.Close()
    assert not worker.is_alive() and opened[0].closed == 1
    assert seen == ([] if failure == 'closing' else ['fresh'])
    assert calls == [.1] * {'timeout': 2, 'dds': 4, 'closing': 1, 'handler': 1}[failure]
    if failure == 'dds':
        assert caplog.text.count('Feedback DDS error') == 1


def test_stream_close_during_handler_discards_next_sample(factory):
    opened, channel_type, _ = factory
    entered, release, drained = threading.Event(), threading.Event(), threading.Event()
    values = []

    def stream(channel, timeout):
        try:
            yield 'first'
            yield 'pending'
        finally:
            assert not channel.closed
            drained.set()

    def receive(value):
        values.append(value)
        entered.set()
        assert release.wait(2)

    channel_type.IterRead = stream
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    sub.Init(receive)
    assert entered.wait(2)
    closer = threading.Thread(target=sub.Close)
    closer.start()
    try:
        assert sub._closed.wait(1)
        assert not drained.is_set() and not opened[0].closed
    finally:
        release.set()
        closer.join(2)
    assert values == ['first'] and drained.is_set()
    assert not closer.is_alive() and opened[0].closed == 1


def test_close_interrupts_idle_reader_and_releases_once(factory):
    opened, _, _ = factory
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    sub.Init(lambda _: pytest.fail('no valid sample'))
    worker = sub._thread
    sub.Close(); sub.Close()
    assert not worker.is_alive() and opened[0].closed == 1


@pytest.mark.parametrize('stage', ['reader', 'thread'])
def test_partial_start_failure_preserves_error_and_can_retry(factory, monkeypatch, stage):
    opened, channel_type, _ = factory
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    original_start = threading.Thread.start
    if stage == 'reader': channel_type.fail = True
    else:
        def fail(_): raise RuntimeError('thread_failed')
        monkeypatch.setattr(threading.Thread, 'start', fail)
    channel_type.close_fail = True
    with pytest.raises(RuntimeError, match='init_failed' if stage == 'reader' else 'thread_failed'):
        sub.Init(lambda _: None)
    assert opened[0].closed == 1 and sub._channel is None and sub._thread is None
    sub.Close()
    channel_type.fail = channel_type.close_fail = False
    monkeypatch.setattr(threading.Thread, 'start', original_start)
    sub.Init(lambda _: None); sub.Close()
    assert opened[1].closed == 1


def test_empty_read_logging_is_scoped_not_a_global_error_mute(factory, caplog, request, monkeypatch):
    import logging
    opened, _, _ = factory
    sub = FeedbackSubscriber('rt/lowstate', object); sub.Init()
    logger = logging.getLogger('unitree_sdk2py.core.channel')
    # ROS/other collected modules may disable ancestor propagation. Isolate this
    # test's capture at the logger; restore its propagation setting afterwards.
    monkeypatch.setattr(logger, 'propagate', False)
    logger.addHandler(caplog.handler)
    request.addfinalizer(lambda: logger.removeHandler(caplog.handler))
    def report(error, text):
        try: raise error
        except Exception: logger.warning(text, exc_info=True)
    def read(_):
        report(StopIteration(), 'owned empty read')
        report(RuntimeError('DDS failed'), 'real read failure')
        thread = threading.Thread(target=report, args=(StopIteration(), 'other SDK thread'))
        thread.start(); thread.join()
        return None
    opened[0].Read = read
    assert sub.Read() is None
    report(StopIteration(), 'outside owned read')
    assert [r.message for r in caplog.records] == [
        'real read failure', 'other SDK thread', 'outside owned read']
    def fail(_): raise RuntimeError('escaped read failure')
    opened[0].Read = fail
    with pytest.raises(RuntimeError): sub.Read()
    report(StopIteration(), 'after failed read')
    assert caplog.records[-1].message == 'after failed read'
    sub.Close()


@pytest.mark.parametrize('failure', ['reader', 'handler'])
def test_failed_reader_does_not_emit_or_leave_thread(factory, failure):
    opened, _, _ = factory
    sub = FeedbackSubscriber('rt/sportmodestate', object)
    values = []
    def fail_handler(_): raise RuntimeError('synthetic_handler_failure')
    sub.Init(values.append if failure == 'reader' else fail_handler)
    worker = sub._thread
    opened[0].messages.put(RuntimeError('synthetic_read_failure') if failure == 'reader' else object())
    worker.join(1)
    assert not worker.is_alive() and values == []
    sub.Close(); sub.Close()
    assert opened[0].closed == 1
