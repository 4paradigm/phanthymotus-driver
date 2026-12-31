"""One private ROS executor per Y1 velocity session, on Core's existing DDS context."""
import threading
import time


class ReceiverError(RuntimeError):
    pass


class ServoReceiver:
    def __init__(self, wake):
        self.wake = wake
        self.closing = threading.Event()
        self.node = self.executor = self.thread = None
        self.error = self.heartbeat = None

    def start(self, context, namespace, inputs):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        self.node = Node('cruzr_base_servo', namespace=namespace, context=context)
        for topic, callback in inputs:
            self.node.create_subscription(String, topic, callback, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor(context=context)
        if not self.executor.add_node(self.node):
            raise ReceiverError('base_servo_receiver_node_not_added')
        # Check the wait set before reporting readiness. No concurrent spin here.
        self.executor.spin_once(timeout_sec=0.)
        self.heartbeat = time.monotonic()
        thread = threading.Thread(target=self._listen, name='y1-servo-rx', daemon=True)
        thread.start()
        self.thread = thread

    def _listen(self):
        try:
            while not self.closing.is_set():
                self.executor.spin_once(timeout_sec=.05)
                self.heartbeat = time.monotonic()
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
        finally:
            if not self.closing.is_set():
                self.error = self.error or 'unexpected_exit'
                self.wake.set()

    def status(self):
        # Elapsed time since spin returned, independent of whether Navi is idle.
        age = None if self.heartbeat is None else round((time.monotonic() - self.heartbeat) * 1000, 1)
        error = self.error or ('spin_stalled' if age is not None and age > 300 else None)
        state = ('stopping' if self.closing.is_set() else 'error' if error
                 else 'starting' if age is None else 'running')
        return {'state': state, 'spin_age_ms': age, 'error': error}

    def check(self):
        status = self.status()
        if status['state'] != 'running':
            raise ReceiverError('base_servo_receiver_failed: ' + (status['error'] or status['state']))

    def close(self):
        self.closing.set()
        if self.thread:
            self.thread.join(timeout=.25)
            if self.thread.is_alive():
                # Keep handles and ownership for an explicit stop retry.
                raise ReceiverError('base_servo_receiver_stop_unconfirmed')
            self.thread = None
        if self.executor:
            self.executor.remove_node(self.node)
            self.executor.shutdown()
            self.executor = None
        if self.node:
            # All callbacks run inside spin_once. Only destroy after its thread exits.
            self.node.destroy_node()
            self.node = None
