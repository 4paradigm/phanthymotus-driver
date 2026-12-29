"""Exercise the bundled SDK channel without starting DDS, ROS or any robot."""
import importlib
from pathlib import Path
from queue import Empty, Queue
import sys
import threading
from types import ModuleType, SimpleNamespace

import pytest


@pytest.fixture
def channel_module(monkeypatch):
    # Load the shipped channel and BQueue, not the SDK package's robot imports.
    sdk = ModuleType('offline_g1_sdk')
    sdk.__path__ = [str(Path(__file__).resolve().parents[1] / 'unitree_sdk2py')]
    monkeypatch.setitem(sys.modules, sdk.__name__, sdk)
    for part in ('utils', 'core'):
        package = ModuleType(sdk.__name__ + '.' + part)
        package.__path__ = [str(Path(sdk.__path__[0]) / part)]
        monkeypatch.setitem(sys.modules, package.__name__, package)

    class Invalid:
        pass

    class TransportError(Exception):
        pass

    for key, values in {
        'domain': dict(Domain=object, DomainParticipant=object),
        'internal': dict(dds_c_t=SimpleNamespace(publication_matched_status=int), InvalidSample=Invalid),
        'pub': dict(DataWriter=object), 'sub': dict(DataReader=object),
        'topic': dict(Topic=lambda *args: object()),
        'qos': dict(Qos=lambda history: history,
                    Policy=SimpleNamespace(History=SimpleNamespace(KeepLast=lambda n: n))),
        'core': dict(DDSException=TransportError, Listener=SimpleNamespace),
        'util': dict(duration=lambda seconds: seconds),
    }.items():
        monkeypatch.setitem(sys.modules, 'cyclonedds.' + key, SimpleNamespace(**values))

    try:
        yield importlib.import_module('offline_g1_sdk.core.channel')
    finally:
        for name in list(sys.modules):
            if name.startswith('offline_g1_sdk.'):
                sys.modules.pop(name, None)


def test_queued_receive_does_not_decode_on_dds_callback_thread(channel_module, monkeypatch):
    sdk = channel_module
    packets = Queue()
    received = []
    readers = []
    finished = threading.Event()
    entered = threading.Event()

    class Reader:
        def __init__(self, participant, topic, qos, listener=None):
            readers.append(self)
            self.listener = listener

        def take_iter(self, timeout):
            assert 0 < timeout <= .1
            self.worker = threading.current_thread()
            entered.set()
            while True:
                try:
                    packet = packets.get(timeout=timeout)
                except Empty:
                    return
                if isinstance(packet, Exception):
                    raise packet
                yield packet

    def callback(value):
        received.append((value, threading.current_thread()))
        if value == 'b':
            finished.set()

    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, 'test/queue', str)
    channel.SetReader(handler=callback, queueLen=10)
    try:
        assert readers[0].listener is None
        assert entered.wait(1)
        for packet in (sdk.InvalidSample(), 'a', sdk.DDSException(), 'b'):
            packets.put(packet)
        assert finished.wait(2)
        assert [value for value, _ in received] == ['a', 'b']
        consumer = received[0][1]
        assert consumer.name == 'ch_reader' and consumer is not readers[0].worker
    finally:
        channel.CloseReader()
    assert not consumer.is_alive() and not readers[0].worker.is_alive()


def test_queue_full_preserves_older_replies_under_load(channel_module, monkeypatch):
    sdk = channel_module
    handling, resume = threading.Event(), threading.Event()
    enqueued, done = threading.Event(), threading.Event()
    calls = []

    class Reader:
        def __init__(self, participant, topic, qos, listener=None):
            assert listener is None
            self.first = True

        def take_iter(self, timeout):
            if self.first:
                self.first = False
                yield 1
                assert handling.wait(1)
                yield 2
                yield 3  # Must not displace 2 in the original one-slot BQueue.
                enqueued.set()
            threading.Event().wait(timeout)

    def handler(value):
        calls.append(value)
        if value == 1:
            handling.set()
            resume.wait(2)
        else:
            done.set()

    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, 'test/queue', int)
    channel.SetReader(handler=handler, queueLen=1)
    try:
        assert enqueued.wait(1)
        resume.set()
        assert done.wait(1)
    finally:
        resume.set()
        channel.CloseReader()
    assert calls == [1, 2]


@pytest.mark.parametrize('stage', ['create', 'start'])
def test_take_thread_start_failure_releases_queue_and_allows_retry(channel_module, monkeypatch, stage):
    sdk = channel_module
    start = threading.Thread.start
    workers = []

    class Reader:
        def __init__(self, participant, topic, qos, listener=None):
            self.listener = listener

        def take_iter(self, timeout):
            yield 1
            threading.Event().wait(timeout)

    def start_one(thread):
        if thread.name == 'ch_take':
            raise RuntimeError('thread not available')
        workers.append(thread)
        start(thread)

    def create(**args):
        if stage == 'create' and args['name'] == 'ch_take':
            raise RuntimeError('thread not available')
        return threading.Thread(**args)

    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, 'test/restart', int)
    with monkeypatch.context() as mp:
        mp.setattr(sdk, 'Thread', create)
        mp.setattr(threading.Thread, 'start', start_one)
        with pytest.raises(RuntimeError, match='thread not available'):
            channel.SetReader(handler=lambda _: None, queueLen=1)
    assert len(workers) == int(stage == 'start') and all(not t.is_alive() for t in workers)
    event = threading.Event()
    channel.SetReader(handler=lambda _: event.set(), queueLen=1)
    try:
        assert event.wait(1)
    finally:
        channel.CloseReader()


def test_direct_callback_keeps_listener_and_ignores_empty_take(channel_module, monkeypatch):
    sdk = channel_module
    received, readers = [], []

    class Reader:
        def __init__(self, participant, topic, qos, listener=None):
            self.listener = listener
            readers.append(self)

        def take(self, count):
            assert count == 1
            return self.batch

    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, 'test/direct', int)
    channel.SetReader(handler=received.append)
    try:
        reader, = readers
        for reader.batch in ([], [sdk.InvalidSample()], [42]):
            reader.listener.on_data_available(reader)
        assert received == [42]
    finally:
        channel.CloseReader()


@pytest.mark.parametrize('name, qos, depth', [
    ('rt/api/robot/response', None, 10), ('rt/api/robot/request', None, 10),
    ('rt/slam_info', None, 10), ('rt/slam_key_info', None, 10), ('rt/audio_msg', None, 10),
    ('rt/api/robot/response', 2, 2), ('rt/lowstate', None, 1),
    ('rt/unitree/slam_mapping/points', None, 1), ('new/event/topic', None, 10),
])
def test_queued_events_retain_bursts_without_enlarging_sensor_history(channel_module, monkeypatch, name, qos, depth):
    sdk = channel_module
    received, histories = [], []
    done = threading.Event()

    class Reader:
        def __init__(self, participant, topic, policy, listener=None):
            histories.append(policy or 1)
            self.burst = [1, 2][-histories[0]:]

        def take_iter(self, timeout):
            while self.burst:
                yield self.burst.pop(0)
            threading.Event().wait(timeout)

    def handler(reply):
        received.append(reply)
        if reply == 2:
            done.set()

    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, name, object)
    if name in ('rt/lowstate', 'rt/unitree/slam_mapping/points'):
        # Exercise the sensor's subscription path down to the DDS reader.
        monkeypatch.setattr(sdk, 'ChannelFactory',
                            lambda: SimpleNamespace(CreateChannel=lambda *_: channel))
        sdk.ChannelSubscriber(name, object).Init(handler, 10, latest_only=True)
    else:
        channel.SetReader(qos=qos, handler=handler, queueLen=10)
    try:
        assert done.wait(1)
    finally:
        channel.CloseReader()
    assert histories == [depth]
    assert received == [1, 2][-depth:]


def test_queued_failure_logs_once_until_recovery(channel_module, monkeypatch):
    sdk = channel_module
    records = []
    monkeypatch.setattr(sdk._log, 'warning', lambda *a, **kw: records.append(a))
    attempts = iter([False]*12 + [True] + [False]*4)
    stopped = threading.Event()
    delays = []
    monkeypatch.setattr(stopped, 'wait', delays.append)

    class Reader:
        def take_iter(self, timeout):
            ok = next(attempts, None)
            if ok is None:
                stopped.set()
            elif ok:
                yield 1
            else:
                raise sdk.DDSException()

    sdk.Channel._Channel__Reader._Reader__TakeQueued(sdk.BQueue(10), stopped, Reader())
    assert delays == [.1]*16
    assert len(records) == 2


def test_latest_only_subscriber_keeps_one_dds_sample(channel_module, monkeypatch):
    sdk = channel_module
    settings = []
    ch = SimpleNamespace(SetReader=lambda qos, handler, n: settings.append((qos, n)))
    monkeypatch.setattr(sdk, "ChannelFactory", lambda: SimpleNamespace(CreateChannel=lambda *_: ch))
    sdk.ChannelSubscriber("sensor", int).Init(lambda _: None, 10, latest_only=True)
    sdk.ChannelSubscriber("events", int).Init(lambda _: None, 10)
    assert settings == [(1, 10), (None, 10)]


def test_handler_close_during_owner_shutdown_is_idempotent(channel_module, monkeypatch):
    sdk = channel_module
    entered, owner_stopping = threading.Event(), threading.Event()
    original = sdk.BQueue.Interrupt

    def notify(queue):
        owner_stopping.set()
        original(queue)

    class Reader:
        def __init__(self, *args):
            pass

        def take_iter(self, timeout):
            yield 1
            owner_stopping.wait(timeout)

    def handler(_):
        entered.set()
        if owner_stopping.wait(1):
            channel.CloseReader()

    monkeypatch.setattr(sdk.BQueue, 'Interrupt', notify)
    monkeypatch.setattr(sdk, 'DataReader', Reader)
    channel = sdk.Channel(None, 'test/stop', object)
    channel.SetReader(handler=handler, queueLen=1)
    assert entered.wait(1)
    channel.CloseReader()
    channel.CloseReader()


def test_queued_reader_creation_failure_cannot_leak_a_dispatch_thread(channel_module, monkeypatch):
    sdk = channel_module
    channel = sdk.Channel(None, 'test/start', str)
    before = set(threading.enumerate())

    def fail(*args):
        raise RuntimeError('no reader')

    monkeypatch.setattr(sdk, 'DataReader', fail)
    try:
        with pytest.raises(RuntimeError, match='no reader'):
            channel.SetReader(handler=lambda _: None, queueLen=10)
        assert not [t for t in threading.enumerate() if t not in before and t.name == 'ch_reader']
    finally:
        channel.CloseReader()
