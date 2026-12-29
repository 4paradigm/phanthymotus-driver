"""Independent UDP publisher; no robot, SDK output, or shared-process delivery."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER))


def test_slow_decode_cannot_block_another_reader_or_hide_source_age():
    result = subprocess.run([sys.executable, __file__, 'reader'], capture_output=True,
                            text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr


def initialize():
    from unitree_sdk2py.core import channel as sdk
    sdk.ChannelConfigHasInterface = '''<CycloneDDS><Domain><General>
      <Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast>
      </General><Discovery><ParticipantIndex>auto</ParticipantIndex>
      <Peers><Peer Address="127.0.0.1"/></Peers></Discovery>
      <Tracing><Verbosity>none</Verbosity></Tracing></Domain></CycloneDDS>'''
    sdk.ChannelFactoryInitialize(97, 'lo')
    return sdk


def tick_only_low_state():
    """Prepare the constant motor data once for this publisher's one LowState."""
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    msg = unitree_hg_msg_dds__LowState_()
    templates = {}

    def serialize(*, use_version_2=None):
        prefix, suffix = templates[use_version_2]
        return prefix + msg.tick.to_bytes(4, sys.byteorder) + suffix

    # CycloneDDS chooses the representation in DataWriter.write. Locate tick
    # from the real IDL bytes, then check the whole frame with all four bytes
    # changed. Never assume a CDR offset or share a layout between encodings.
    for version in (None, False, True):
        msg.tick = 0x01020304
        packet = msg.serialize(use_version_2=version)
        marker = msg.tick.to_bytes(4, sys.byteorder)
        assert packet.count(marker) == 1
        templates[version] = packet.split(marker, 1)
        msg.tick = 0xFEFDFCFB
        assert serialize(use_version_2=version) == msg.serialize(use_version_2=version)
    # Only this instance has a fixed payload apart from the live tick.
    msg.serialize = serialize
    return msg


def writer():
    print("writer: loading SDK", file=sys.stderr, flush=True)
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
    sdk = initialize()
    publisher = sdk.ChannelPublisher('rt/lowstate', LowState_)
    publisher.Init()
    callbacks = sdk.ChannelPublisher('test/sdk_callback', String_)
    callbacks.Init()
    msg = tick_only_low_state()
    print("writer: initialized", file=sys.stderr, flush=True)
    if '--wait-reader' in sys.argv and sys.stdin.readline() != 'ready\n':
        raise RuntimeError("reader closed before starting the measurement")
    time.sleep(1)
    print("writer: publishing", file=sys.stderr, flush=True)
    start = time.monotonic()
    count = 0
    per_second = [0, 0, 0]
    tight_pairs = 0
    previous = None
    while (elapsed := time.monotonic()-start) < 3:
        if previous is not None and elapsed-previous < .0005:
            tight_pairs += 1
        previous = elapsed
        msg.tick = (time.monotonic_ns()//1_000_000) & 0xffffffff
        assert publisher.Write(msg)
        assert callbacks.Write(String_(str(msg.tick)))
        count += 1
        per_second[int(elapsed)] += 1
        time.sleep(max(0., start+count*.001-time.monotonic()))
    print(json.dumps({'count': count, 'per_second': per_second, 'last_tick': msg.tick,
                      'pairs_under_half_ms': tight_pairs}), flush=True)
    print("writer: draining", file=sys.stderr, flush=True)
    time.sleep(.5)
    publisher.Close()
    callbacks.Close()
    print("writer: closed", file=sys.stderr, flush=True)


def reader():
    from sdk_adapter import configure_feedback_scheduling
    configure_feedback_scheduling()  # Same dedicated reader process policy as main.py.
    # Overlap cold imports in the two interpreters. The independent writer
    # cannot send until every reader is installed. Files, unlike unread pipes,
    # cannot stall the writer behind SDK diagnostics during the sampling loop.
    with tempfile.TemporaryFile(mode='w+', encoding='utf-8') as output, \
            tempfile.TemporaryFile(mode='w+', encoding='utf-8', errors='replace') as errors:
        producer = subprocess.Popen([sys.executable, __file__, 'writer', '--wait-reader'],
                                    stdin=subprocess.PIPE, stdout=output, stderr=errors, text=True)
        try:
            _check_readers(producer, output, errors)
        finally:
            if producer.poll() is None:
                producer.kill()
                producer.wait()
            if not producer.stdin.closed:
                producer.stdin.close()
            errors.seek(0)
            print(errors.read()[-2048:], file=sys.stderr, flush=True)


def _check_readers(producer, output, errors):
    import threading
    import weakref
    from cyclonedds.qos import Policy
    from cyclonedds.sub import DataReader
    from sdk_adapter import FeedbackSubscriber
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
    from arm_stream import ArmStreamExecutor
    from low_state import LowStateSource
    sdk = initialize()
    # The shipped SDK must keep streaming reads across vendor upgrades.
    # Legacy installations are covered separately by the bounded-read tests.
    assert callable(getattr(sdk.Channel, 'IterRead', None))
    original_init, original_take = DataReader.__init__, DataReader.take
    readers = []
    def track_reader(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        # Weak references must not keep a DDS reader alive after Driver Close.
        readers.append(weakref.ref(self))
    DataReader.__init__ = track_reader
    decode_threads = set()
    def slow_take(self, *args, **kwargs):
        # Only G1 LowState decoding is moved off the shared DDS receive thread.
        if getattr(self, 'slow_decode', False):
            decode_threads.add(threading.current_thread())
            time.sleep(.004)
        return original_take(self, *args, **kwargs)
    DataReader.take = slow_take
    source = LowStateSource()
    source.start()
    assert len(readers) == 1
    assert readers[0]().get_qos()[Policy.History] == Policy.History.KeepLast(1)
    readers[0]().slow_decode = True
    arm = ArmStreamExecutor({}, 'test', None, low_state=source)
    arm.start()
    callback_ages = []
    other = FeedbackSubscriber('test/sdk_callback', String_)
    other.Init(lambda msg: callback_ages.append((time.monotonic_ns()//1_000_000-int(msg.data)) & 0xffffffff))
    other_worker = other._thread
    assert readers[-1]().get_qos()[Policy.History] == Policy.History.KeepLast(1)
    # Also retain the original proof that LowState decode cannot block SDK RPC-style callbacks.
    sdk_callback_ages = []
    sdk_callback = sdk.ChannelSubscriber('test/sdk_callback', String_)
    threads_before = set(threading.enumerate())
    sdk_callback.Init(lambda msg: sdk_callback_ages.append(
        (time.monotonic_ns()//1_000_000-int(msg.data)) & 0xffffffff), 10)
    sdk_workers = [thread for thread in threading.enumerate()
                   if thread not in threads_before and thread.name == 'ch_reader']
    assert len(sdk_workers) == 1
    receivers = [thread for thread in threading.enumerate()
                 if thread not in threads_before and thread.name == 'ch_take']
    assert len(receivers) == 1
    samples = []
    last_tick = None
    try:
        producer.stdin.write('ready\n')
        producer.stdin.close()
        deadline = time.monotonic()+7
        while producer.poll() is None and time.monotonic()<deadline:
            state = arm._snapshot()
            tick = state.get('source_tick')
            if tick is not None and tick != last_tick:
                samples.append(((time.monotonic_ns()//1_000_000-tick) & 0xffffffff,
                                (time.monotonic_ns()-state['arm_ns'])/1e6))
                last_tick = tick
            time.sleep(.01)
        producer.wait(timeout=2)
        errors.seek(0)
        assert producer.returncode == 0, errors.read()[-2048:]
        output.seek(0)
        sent = json.load(output)
        print(json.dumps({'writer': sent, 'switch_s': sys.getswitchinterval(),
                          'callbacks': len(callback_ages),
                          'sdk_callbacks': len(sdk_callback_ages), 'samples': len(samples),
                          'max_callback_ms': max(callback_ages, default=None),
                          'max_sdk_ms': max(sdk_callback_ages, default=None),
                          'max_source_ms': max((age for age, _ in samples), default=None),
                          'max_arm_ms': max((age for _, age in samples), default=None)}), flush=True)
        assert sent['count'] > 2000
        assert len(callback_ages) > 2000 and len(samples) > 100
        assert max(callback_ages) < 100, callback_ages
        assert decode_threads == {source._thread}
        assert len(sdk_callback_ages) > 2000
        assert max(sdk_callback_ages) < 100, sdk_callback_ages
        assert max(age for age, _ in samples) < 100, samples
        assert max(age for _, age in samples) < 100, samples
    finally:
        if producer.poll() is None: producer.kill(); producer.wait()
        arm.stop()
        worker = source._thread
        source.stop(); source.stop()
        assert not worker.is_alive() and source.snapshot() is None
        other.Close()
        other.Close()  # Driver teardown is idempotent even though SDK Close is not.
        assert not other_worker.is_alive() and other._channel is None
        sdk_callback.Close()  # Restored SDK readers are closed exactly once.
        assert all(not thread.is_alive() for thread in sdk_workers)
        assert not receivers[0].is_alive()
        DataReader.take = original_take
        DataReader.__init__ = original_init


if __name__ == '__main__':
    (writer if sys.argv[1] == 'writer' else reader)()
