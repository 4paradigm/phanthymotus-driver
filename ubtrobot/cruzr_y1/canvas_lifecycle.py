"""Y1's card lifecycle belongs to Core's explicit canvas start/stop calls."""
import threading


class CanvasCard:
    def __init__(self, card):
        self.card, self.started = card, False
        self.instances = set()
        self.lock = threading.RLock()

    def get_tool(self):
        return self.card.get_tool()

    def start(self):
        # vendor_runtime.start_all is construction/boot, not canvas admission.
        return {'state': 'idle'}

    def stop(self):
        with self.lock:
            if self.started:
                result = self.card.dispatch('stop', {})
                if not isinstance(result, dict) or result.get('state') != 'error':
                    self.started = False
                    self.instances.clear()
                return result
            return {'state': 'idle'}

    def dispatch(self, action, args):
        with self.lock:
            if action == 'stop':
                result = self.card.dispatch(action, args) if self.started else {'state': 'idle'}
                if result.get('state') != 'error':
                    if args.get('instance_id'):
                        self.instances.discard(args['instance_id'])
                    else: self.instances.clear()
                    self.started = bool(self.instances)
                return result
            if action not in ('start', 'config', 'info', 'read', 'model') and not self.started:
                return {'state': 'error', 'error': 'card_not_started: enable intelligent control first'}
            result = self.card.dispatch(action, args)
            if action == 'start' and isinstance(result, dict) and result.get('state') in ('ready', 'running'):
                self.instances.add(args.get('instance_id', 'single'))
                self.started = True
            return result
