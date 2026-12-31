"""Y1's card lifecycle belongs to Core's explicit canvas start/stop calls."""
import threading


class CanvasCard:
    def __init__(self, card):
        self.card, self.started = card, False
        self.instances = set()
        self.lock = threading.RLock()
        self._operations = threading.Condition(self.lock)
        self._busy = set()

    def get_tool(self):
        return self.card.get_tool()

    def response_sent(self, action_id):
        # Preserve the runtime's admission marker through this wrapper.
        hook = getattr(self.card, 'response_sent', None)
        if hook is not None:
            hook(action_id)

    def start(self):
        # vendor_runtime.start_all is construction/boot, not canvas admission.
        return {'state': 'idle'}

    def stop(self):
        return self.dispatch('stop', {})

    def dispatch(self, action, args):
        # The single base servo owns its start/cancel fence. In particular, a
        # stop during admission or after a lost mode reply cannot be skipped.
        if getattr(type(self.card), 'MANAGES_CANVAS_LIFECYCLE', False) is True:
            return self.card.dispatch(action, args)
        # A camera can be waiting for calibration before its first running
        # acknowledgement. A concurrent stop must not mistake that for idle.
        # Never queue a motion interrupt behind the start of an actuator.
        if (action not in ('start', 'config', 'stop') or
                getattr(type(self.card), 'SERIALIZE_INSTANCE_LIFECYCLE', False) is not True):
            return self._dispatch(action, args)
        ident = args.get('instance_id')
        key = ident if isinstance(ident, str) and ident else None
        with self._operations:
            self._operations.wait_for(lambda: not self._busy or
                                      (key is not None and None not in self._busy and key not in self._busy))
            self._busy.add(key)
        try:
            return self._dispatch(action, args)
        finally:
            with self._operations:
                self._busy.remove(key)
                self._operations.notify_all()

    def _dispatch(self, action, args):
        if action == 'stop':
            with self.lock:
                started = self.started
            result = self.card.dispatch(action, args) if started else {'state': 'idle'}
            if not isinstance(result, dict) or result.get('state') != 'error':
                with self.lock:
                    if args.get('instance_id'):
                        self.instances.discard(args['instance_id'])
                    else:
                        self.instances.clear()
                    self.started = bool(self.instances)
            return result
        if action not in ('start', 'config', 'info', 'read', 'model'):
            with self.lock:
                started = self.started
            if not started:
                return {'state': 'error', 'error': 'card_not_started: enable intelligent control first'}
        result = self.card.dispatch(action, args)
        if action == 'start' and isinstance(result, dict) and result.get('state') in ('ready', 'running'):
            with self.lock:
                self.instances.add(args.get('instance_id', 'single'))
                self.started = True
        return result
