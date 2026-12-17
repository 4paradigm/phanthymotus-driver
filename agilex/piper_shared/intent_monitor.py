"""Independent read-only Joints card on the control runtime's shared receiver."""
from copy import deepcopy
from common.vendor_runtime import tool
from .monitor import PiperMonitorPlugin
from .cards import public_error
import threading


class MonitorConnection:
    def __init__(self, runtime, monitor, *, auto_connect=False):
        self.runtime = runtime
        self.monitor = monitor
        self.auto_connect = auto_connect
        self._connection_stop = threading.Event()
        self._connection_thread = None
        self._connection_lock = threading.Lock()
        self._connection_error = None

    def start(self):
        with self._connection_lock:
            if (self._connection_stop.is_set() and self._connection_thread is not None
                    and self._connection_thread.is_alive()):
                raise RuntimeError("只读连接仍在结束，请稍后重启检测")
            self.monitor.start()
            if self.auto_connect and self.runtime.driver is None:
                if self._connection_thread is None or not self._connection_thread.is_alive():
                    self._connection_stop.clear()
                    self._connection_thread = threading.Thread(target=self._connect_shared, daemon=True,
                                                               name="piper-pose-connection")
                    self._connection_thread.start()
        return self.info()

    def stop(self):
        with self._connection_lock:
            self._connection_stop.set()
            self.monitor.stop()
            thread = self._connection_thread
            if thread is not None:
                thread.join(timeout=2)
        return self.info()

    def info(self):
        info = self.monitor.info()
        info["topic_out"] = self.monitor._topics()[:1]
        info["connection_error"] = self._connection_error
        thread = self._connection_thread
        info["connection_stopping"] = bool(
            self._connection_stop.is_set() and thread is not None and thread.is_alive())
        if info["connection_stopping"]:
            info["state"] = "stopping"
        return info

    def _connect_shared(self):
        # The user requested automatic detection without a read button. Only
        # initialize the same shared CAN listener, outside the sampler/ROS timer.
        # Do not acquire the action lock, change permission, or send controls.
        runtime = self.runtime
        while not self._connection_stop.is_set():
            if not runtime.closed and not runtime.gate.locked() and runtime.connection_lock.acquire(blocking=False):
                try:
                    if not self._connection_stop.is_set():
                        previous_driver = runtime.driver
                        try:
                            runtime.connected(cancel_event=self._connection_stop)
                        finally:
                            # The event may be set just after connected's final
                            # cancellation check. Roll back only a connection
                            # created by this worker, while still holding the
                            # shared connection lock. A control caller cannot
                            # acquire/use it between creation and rollback.
                            if (self._connection_stop.is_set() and previous_driver is None
                                    and runtime.driver is not None):
                                runtime.disconnect()
                        self._connection_error = None
                        return
                except Exception as exc:
                    if not self._connection_stop.is_set():
                        self._connection_error = str(exc).replace("\n", " ")[:200]
                finally:
                    runtime.connection_lock.release()
            self._connection_stop.wait(2)


class IntentMonitor(MonitorConnection):
    def __init__(self, *args, joints_card=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.joints_card = joints_card

    def get_tools(self):
        model = deepcopy(self.monitor.get_tools()[1])
        model['title'] = 'Skeleton model'
        model['description'] = 'PiPER URDF for the monitor renderer; no control commands.'
        if not self.joints_card:
            return [model]
        joints = tool('joints', 'sensor',
            'Read-only PiPER joint feedback at 10 Hz. No motor, mode or motion commands. '
            'Monitoring is independent of Arm control. Stale feedback freezes the skeleton.',
            {'type': 'object', 'properties': {}, 'additionalProperties': False},
            topic_out=self.monitor._topics())
        joints['title'] = 'Joints'
        return [joints, model]

    def start(self):
        if self.joints_card:
            with self.runtime.lifecycle:
                if self.runtime.closed:
                    if self.runtime.gate.locked():
                        raise RuntimeError('The driver is stopping; wait before starting Joints.')
                    # Reopen only the read receiver after a global stop. The
                    # control card still needs its own Start before any action.
                    self.runtime.closed = False
                    self.runtime.stopped_cards.add('arm_control')
                    self.runtime.cancel.clear()
        try:
            return super().start()
        except RuntimeError as exc:
            if not self.joints_card:
                raise
            raise RuntimeError(public_error(exc)) from exc

    def info(self):
        result = super().info()
        if self.joints_card and result['connection_error']:
            result['connection_error'] = public_error(result['connection_error'])
        return result

    def dispatch(self, action, args):
        if args.get('_tool_name') == 'model':
            return self.monitor.dispatch(action, args)
        # Generic Core sensor Info adds an unused empty input_topic.
        allowed = {'action', 'instance_id', '_tool_name'}
        if args.get('input_topic') == '':
            allowed.add('input_topic')
        if set(args) - allowed:
            raise ValueError('Joints does not accept control parameters.')
        if action == 'joints':
            action = 'info'
        if action not in {'start', 'stop', 'info'}:
            raise ValueError('Joints only supports read-only lifecycle operations.')
        return getattr(self, action)()


def add_intent_monitor(plugins, config, ros2, *, joints_card=False):
    runtime = plugins[0]
    monitor = PiperMonitorPlugin(runtime.read_monitor_snapshot,
        namespace=runtime.topic.rsplit('/', 1)[0].strip('/'), device_name='PiPER ' + config.get('can_interface', 'can0'),
        ros2=ros2, language='en', publish_parameters=not joints_card)
    background = IntentMonitor(runtime, monitor, auto_connect=True, joints_card=joints_card)
    runtime.monitor_service = background
    return [*plugins, background]
