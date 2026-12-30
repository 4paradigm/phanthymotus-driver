"""Y1's card lifecycle belongs to Core's explicit canvas start/stop calls."""
import threading


class CanvasCard:
    def __init__(self, card):
        self.card, self.started = card, False
        self.instances = set()
        self.lock = threading.RLock()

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
        with self.lock:
            if not self.started:
                return {'state': 'idle'}
        # The process ends after this: a card whose stop goes on in the
        # background can offer `shutdown` to wait longer for it.
        shutdown = getattr(type(self.card), 'shutdown', None)
        result = shutdown(self.card) if shutdown else self.card.dispatch('stop', {})
        if not isinstance(result, dict) or result.get('state') != 'error':
            with self.lock:
                self.started = False
                self.instances.clear()
        return result

    def dispatch(self, action, args):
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
