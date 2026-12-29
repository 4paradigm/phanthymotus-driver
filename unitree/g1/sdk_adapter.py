"""G1-owned extensions composed from the bundled SDK's existing interfaces.

No global monkey patches or new DDS participant. A subscriber owns its channel and,
only when a handler is supplied, a bounded-read thread. LowStateSource keeps its
own reader thread. Scheduling is configured only at dedicated process startup.
"""
from contextlib import closing
import json
import logging
import os
import sys
import threading
import time


_read_context = threading.local()


def configure_feedback_scheduling():
    """Give peer readers a chance to run during CPU-bound Python IDL decoding.

    The usual 5 ms GIL interval spans five samples at 1 kHz. A latest-only
    reader cannot recover an overwritten sample. This is a process-wide
    scheduling hint, not a deadline or a change to DDS history or timeouts.
    Never change the host on import or lengthen an already shorter interval.
    """
    if os.environ.get('G1_FEEDBACK_SCHEDULING') == 'system':
        logging.getLogger(__name__).info("G1 feedback keeps interpreter switch interval %.6g s",
                                        sys.getswitchinterval())
        return
    half_period = .0005
    if sys.getswitchinterval() > half_period:
        sys.setswitchinterval(half_period)


class _EmptyReadFilter(logging.Filter):
    def filter(self, record):
        # CycloneDDS 0.10.5 signals an empty timed read with StopIteration;
        # the unchanged SDK catches it as a generic error. Only normalize this
        # exact exception inside our reads, never other SDK callers/errors.
        return not (getattr(_read_context, 'active', False)
                    and record.exc_info and record.exc_info[0] is StopIteration)


logging.getLogger('unitree_sdk2py.core.channel').addFilter(_EmptyReadFilter())


def request_reset(client):
    """Send action 99 without awaiting an RPC reply; not physical completion."""
    from unitree_sdk2py.g1.arm.g1_arm_action_api import ROBOT_API_ID_ARM_ACTION_EXECUTE_ACTION
    return client._CallNoReply(ROBOT_API_ID_ARM_ACTION_EXECUTE_ACTION,
                               json.dumps({'data': 99}))


class FeedbackSubscriber:
    """Latest-state subscription using public ChannelFactory/Channel methods.

    Never install an SDK on_data_available callback: its empty-take indexing and
    deserialization run before a user handler could guard them. Read with a
    positive timeout instead, and close once after all owned reads have ended.
    Callers using synchronous Read must stop/join their reader before Close.
    """
    def __init__(self, topic, dtype):
        self._topic, self._dtype = topic, dtype
        self._channel = None
        self._thread = None
        self._closed = threading.Event()
        self._lifecycle_lock = threading.Lock()

    def Init(self, handler=None):
        from cyclonedds.qos import Qos, Policy
        from unitree_sdk2py.core.channel import ChannelFactory
        with self._lifecycle_lock:
            if self._channel is not None:
                return
            channel = ChannelFactory().CreateChannel(self._topic, self._dtype)
            try:
                channel.SetReader(Qos(Policy.History.KeepLast(1)))
                self._channel = channel
                self._closed.clear()
                if handler is not None:
                    thread = threading.Thread(target=self._read_loop, args=(handler,),
                                              name='g1-feedback', daemon=True)
                    thread.start()
                    self._thread = thread
            except Exception:
                self._closed.set()
                self._channel = None
                try:
                    channel.CloseReader()
                except Exception:
                    logging.getLogger(__name__).exception('Failed to close partial feedback reader')
                raise

    def Read(self, timeout=.1):
        from cyclonedds.internal import InvalidSample
        if timeout is None or not 0 < timeout <= .1:
            raise ValueError('feedback_read_timeout_must_be_positive_and_bounded')
        channel = self._channel
        if channel is None or self._closed.is_set():
            return None
        previous = getattr(_read_context, 'active', False)
        _read_context.active = True
        try:
            sample = channel.Read(timeout)
        finally:
            _read_context.active = previous
        return None if isinstance(sample, InvalidSample) else sample

    def _read_loop(self, handler):
        try:
            if self.consume_stream(handler, self._closed):
                return
            # Older SDKs only support one bounded read at a time.
            logging.getLogger(__name__).warning(
                "IterRead unavailable for %s; falling back to bounded SDK Read", self._topic)
            while not self._closed.is_set():
                sample = self.Read()
                if self._closed.is_set():
                    break
                if sample is None:
                    self._closed.wait(.001)
                else:
                    handler(sample)
        except Exception:
            # No fresh callback on failure; consumers retain their stale guards.
            logging.getLogger(__name__).exception('Feedback reader failed: %s', self._topic)

    def consume_stream(self, handler, stopped):
        """Consume on the caller's reader thread. False requests legacy Read."""
        iterate = getattr(self._channel, "IterRead", None)
        if not callable(iterate):
            return False
        from cyclonedds.internal import InvalidSample
        from cyclonedds.core import DDSException

        last_warning = None

        def read_batch():
            nonlocal last_warning
            # Only transport errors restart the wait. A failing application
            # handler must not be interpreted as an idle reader or replayed.
            try:
                yield from iterate(.1)
            except TimeoutError:
                pass
            except DDSException as exc:
                now = time.monotonic()
                if last_warning is None or now - last_warning >= 5.:
                    logging.getLogger(__name__).warning("Feedback DDS error on %s: %s", self._topic, exc)
                    last_warning = now
                stopped.wait(.01)

        # CycloneDDS 0.10.5 take_one creates a new WaitSet/ReadCondition per
        # sample. Reuse them until idle, without adding a listener or queue.
        while not stopped.is_set():
            with closing(read_batch()) as stream:
                for sample in stream:
                    if stopped.is_set():
                        return True
                    if sample is not None and not isinstance(sample, InvalidSample):
                        handler(sample)
                    if stopped.is_set():
                        return True
            stopped.wait(.001)
        return True

    def Close(self):
        with self._lifecycle_lock:
            self._closed.set()
            if self._thread is not None:
                self._thread.join()
                self._thread = None
            channel, self._channel = self._channel, None
            if channel is not None:
                channel.CloseReader()
