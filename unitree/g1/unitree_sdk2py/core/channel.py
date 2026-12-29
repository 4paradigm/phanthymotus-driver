import logging
from contextlib import closing
import time
from typing import Any, Callable
import threading
from threading import Thread, Event

from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.internal import dds_c_t
from cyclonedds.pub import DataWriter
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from cyclonedds.qos import Qos
from cyclonedds.core import DDSException, Listener
from cyclonedds.util import duration
from cyclonedds.internal import dds_c_t, InvalidSample

# for channel config
from .channel_config import ChannelConfigAutoDetermine, ChannelConfigHasInterface

# for singleton
from ..utils.singleton import Singleton
from ..utils.bqueue import BQueue


"""
" class ChannelReader
"""

"""
" class Channel
"""

_log = logging.getLogger(__name__)

class Channel:
    
    """
    " internal class __Reader
    """
    class __Reader:
        def __init__(self):
            self.__closeLock = threading.Lock()
            self.__reader = None
            self.__handler = None
            self.__queue = None
            self.__threadEvent = None
            self.__threadReader = None
            self.__threadTake = None
        
        def Init(self, participant: DomainParticipant, topic: Topic, qos: Qos = None, handler: Callable = None, queueLen: int = 0):
            if handler is None:
                self.__reader = DataReader(participant, topic, qos)
            elif queueLen > 0:
                # A queued SDK callback (including RPC replies) must not take
                # and decode samples on CycloneDDS's shared receive thread.
                # Keep the existing handler queue, capacity and overflow policy.
                self.__reader = DataReader(participant, topic, qos)
                self.__queue = BQueue(queueLen)
                self.__threadEvent = Event()
                args = (self.__queue, self.__threadEvent)
                try:
                    self.__threadReader = Thread(target=self.__ChannelReaderThreadFunc,
                                                 args=(*args, handler), name="ch_reader", daemon=True)
                    self.__threadTake = Thread(target=self.__TakeQueued, args=(*args, self.__reader),
                                               name="ch_take", daemon=True)
                    self.__threadReader.start()
                    self.__threadTake.start()
                except Exception:
                    self.Close()
                    raise
            else:
                self.__handler = handler
                self.__reader = DataReader(participant, topic, qos, Listener(on_data_available=self.__OnDataAvailable))

        def Read(self, timeout: float = None):
            sample = None
            try:
                if timeout is None:
                    sample = self.__reader.take_one()
                else:
                    sample = self.__reader.take_one(timeout=duration(seconds=timeout))
            except DDSException as e:
                _log.warning("[Reader] DDSException: %s", e.msg)
            except TimeoutError as e:
                _log.debug("[Reader] take sample timeout")
            except:
                _log.warning("[Reader] take sample error", exc_info=True)

            return sample

        def IterRead(self, timeout: float):
            # G1 opt-in. One wait set per stream, released on timeout/close.
            return self.__reader.take_iter(timeout=duration(seconds=timeout))

        def Close(self):
            # An in-flight handler and its owner can both request close.
            # Join outside the lock, using only this subscription's objects.
            with self.__closeLock:
                stopped, queue = self.__threadEvent, self.__queue
                workers = self.__threadTake, self.__threadReader
                reader = self.__reader
            if stopped is not None:
                stopped.set()
                queue.Interrupt()
                for thread in workers:
                    if thread is not None and thread.is_alive() and thread is not threading.current_thread():
                        thread.join()
                queue.Clear()
            with self.__closeLock:
                if reader is self.__reader and stopped is self.__threadEvent:
                    self.__threadEvent = self.__queue = None
                    self.__threadTake = self.__threadReader = None
                    self.__reader = None

        @staticmethod
        def __TakeQueued(queue, stopped, reader):
            failures = 0
            while not stopped.is_set():
                try:
                    with closing(reader.take_iter(timeout=duration(seconds=.1))) as samples:
                        for sample in samples:
                            if stopped.is_set():
                                return
                            if sample is not None and not isinstance(sample, InvalidSample):
                                failures = 0
                                queue.Put(sample)
                except TimeoutError:
                    continue
                except Exception:
                    failures += 1
                    if failures == 1 or failures % 100 == 0:
                        _log.warning("[Reader] queued take failed (%d)", failures, exc_info=True)
                    stopped.wait(.1)

        def __OnDataAvailable(self, reader: DataReader):
            samples = []
            try:
                samples = reader.take(1)
            except DDSException as e:
                _log.warning("[Reader] DDSException: %s", e.msg)
                return
            except TimeoutError as e:
                _log.debug("[Reader] take sample timeout")
                return
            except:
                _log.warning("[Reader] take sample error", exc_info=True)
                return

            if not samples:
                return

            # check invalid sample        
            sample = samples[0]
            if isinstance(sample, InvalidSample):
                return

            self.__handler(sample)

        @staticmethod
        def __ChannelReaderThreadFunc(queue, stopped, handler):
            while not stopped.is_set():
                # Bound the wait even if Close interrupts just before Get.
                sample = queue.Get(timeout=.1)
                if sample is not None and not stopped.is_set():
                    handler(sample)

    """
    " internal class __Writer
    """
    class __Writer:
        def __init__(self):
            self.__writer = None
            self.__publication_matched_count = 0
            self.__topic_name = ''
            self.__unmatched_warns = 0
        
        def Init(self, participant: DomainParticipant, topic: Topic, qos: Qos = None,
                 topic_name: str = ''):
            self.__writer = DataWriter(participant, topic, qos, Listener(on_publication_matched=self.__OnPublicationMatched))
            self.__topic_name = topic_name
            time.sleep(0.2)

        def Write(self, sample: Any, timeout: float = None):
            waitsec = 0.0 if timeout is None else timeout

            # check publication_matched_count
            while waitsec > 0.0 and self.__publication_matched_count == 0:
                time.sleep(0.1)
                waitsec = waitsec - 0.1
            #   print(time.time())

            # check waitsec
            if timeout is not None and waitsec <= 0.0:
                # Nothing on the other side ever matched this writer, so the sample
                # was never sent. Callers only surface a generic "send error", which
                # made a persistent failure here look like a mystery: say what is
                # actually wrong. Throttled — the caller already logs every attempt.
                self.__unmatched_warns += 1
                if self.__unmatched_warns == 1 or self.__unmatched_warns % 100 == 0:
                    _log.warning(
                        "[Writer] no subscriber matched %s after %.1fs, sample dropped "
                        "(occurrence %d) — is the peer service running?",
                        self.__topic_name or '<unknown topic>', timeout,
                        self.__unmatched_warns)
                return False

            try:
                self.__writer.write(sample)
            except DDSException as e:
                _log.warning("[Writer] DDSException: %s", e.msg)
                return False
            except Exception as e:
                _log.warning("[Writer] write sample error: %r", e)
                return False

            return True
        
        def Close(self):
            if self.__writer is not None:
                del self.__writer
        
        def __OnPublicationMatched(self, writer: DataWriter, status: dds_c_t.publication_matched_status):
            if status.current_count > 0 and self.__publication_matched_count == 0:
                if self.__unmatched_warns:
                    _log.warning("[Writer] subscriber matched %s, resuming",
                                 self.__topic_name or '<unknown topic>')
                self.__unmatched_warns = 0
            self.__publication_matched_count = status.current_count


    # channel __init__
    def __init__(self, participant: DomainParticipant, name: str, type: Any, qos: Qos = None):
        self.__reader = self.__Reader()
        self.__writer = self.__Writer()
        self.__participant = participant
        self.__name = name
        self.__topic = Topic(self.__participant, name, type, qos)

    def SetWriter(self, qos: Qos = None):
        self.__writer.Init(self.__participant, self.__topic, qos, self.__name)

    def SetReader(self, qos: Qos = None, handler: Callable = None, queueLen: int = 0):
        # Match the caller's queue for bursts unless it specified a policy.
        if qos is None and handler is not None and queueLen > 0:
            from cyclonedds.qos import Policy
            qos = Qos(Policy.History.KeepLast(queueLen))
        self.__reader.Init(self.__participant, self.__topic, qos, handler, queueLen)
        
    def Write(self, sample: Any, timeout: float = None):
        return self.__writer.Write(sample, timeout)

    def Read(self, timeout: float = None):
        return self.__reader.Read(timeout)

    def IterRead(self, timeout: float):
        """Read a listener-free channel until idle. The caller owns the iterator."""
        if not 0 < timeout <= 0.1:
            raise ValueError("invalid G1 feedback timeout")
        return self.__reader.IterRead(timeout)

    def CloseReader(self):
        self.__reader.Close()

    def CloseWriter(self):
        self.__writer.Close()


"""
" class ChannelFactory
"""
class ChannelFactory(Singleton):
    __domain = None
    __participant = None
    __qos = None

    __initialized = False
    __init_lock = threading.Lock()

    def __init__(self):
        super().__init__()

    def Init(self, id: int, networkInterface: str = None, qos: Qos = None):
        if self.__class__.__initialized:
            return True
        
        with self.__class__.__init_lock:
            if self.__class__.__initialized:
                return True
            
            config = None
            # choose config
            if networkInterface is None:
                config = ChannelConfigAutoDetermine
            else:
                config = ChannelConfigHasInterface.replace('$__IF_NAME__$', networkInterface)

            try:
                self.__class__.__domain = Domain(id, config)
            except DDSException as e:
                _log.error("[ChannelFactory] create domain error: %s", e.msg)
                return False
            except:
                _log.error("[ChannelFactory] create domain error")
                return False

            try:
                self.__class__.__participant = DomainParticipant(id)
            except DDSException as e:
                _log.error("[ChannelFactory] create domain participant error: %s", e.msg)
                return False
            except:
                _log.error("[ChannelFactory] create domain participant error")
                return False

            self.__class__.__qos = qos
            self.__class__.__initialized = True
            return True

    def CreateChannel(self, name: str, type: Any):
        return Channel(self.__class__.__participant, name, type, self.__class__.__qos)

    def CreateSendChannel(self, name: str, type: Any):
        channel = self.CreateChannel(name, type)
        channel.SetWriter(None)
        return channel

    def CreateRecvChannel(self, name: str, type: Any, handler: Callable = None, queueLen: int = 0):
        channel = self.CreateChannel(name, type)
        channel.SetReader(None, handler, queueLen)
        return channel


"""
" class ChannelPublisher
"""
class ChannelPublisher:
    def __init__(self, name: str, type: Any):
        factory = ChannelFactory()
        self.__channel = factory.CreateChannel(name, type)
        self.__inited = False

    def Init(self):
        if not self.__inited:
            self.__channel.SetWriter(None)
            self.__inited = True

    def Close(self):
        self.__channel.CloseWriter()
        self.__inited = False

    def Write(self, sample: Any, timeout: float = None):
        return self.__channel.Write(sample, timeout)

"""
" class ChannelSubscriber
"""
class ChannelSubscriber:
    def __init__(self, name: str, type: Any):
        factory = ChannelFactory()
        self.__channel = factory.CreateChannel(name, type)
        self.__inited = False

    def Init(self, handler: Callable = None, queueLen: int = 0, *, latest_only: bool = False):
        if not self.__inited:
            # State readers keep a single DDS sample even if their handler
            # has a longer queue. Event/RPC readers retain distinct replies.
            qos = None
            if latest_only:
                from cyclonedds.qos import Policy
                qos = Qos(Policy.History.KeepLast(1))
            self.__channel.SetReader(qos, handler, queueLen)
            self.__inited = True

    def Close(self):
        self.__channel.CloseReader()
        self.__inited = False

    def Read(self, timeout: int = None):
        return self.__channel.Read(timeout)

"""
" function ChannelFactoryInitialize. used to intialize channel everenment.
"""
def ChannelFactoryInitialize(id: int = 0, networkInterface: str = None):
    factory = ChannelFactory()
    if not factory.Init(id, networkInterface):
        raise Exception("channel factory init error.")
