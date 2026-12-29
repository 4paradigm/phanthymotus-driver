"""Independent AS2 motion, read-only servo state and RGB LED workers."""
import multiprocessing
import queue
import threading
import time


def _install_logsafe():
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except (ImportError, TypeError):
        pass


def _serve(commands, results, interface, kind):
    _install_logsafe()
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        ChannelFactoryInitialize(0, interface or None)
        if kind in ("sport", "servo_state"):
            from unitree_sdk2py.as2.sport.sport_client import SportClient
            client = SportClient()
            client.SetTimeout(RpcProxy.SERVO_STATE_SDK_TIMEOUT_S if kind == "servo_state"
                              else RpcProxy.SPORT_SDK_TIMEOUT_S)
        else:
            from unitree_sdk2py.a2.audio.audio_client import AudioClient
            client = AudioClient()
            client.SetTimeout(2.0)
        client.Init()
        results.put({"ready": True})
    except Exception as exc:
        results.put({"startup_error": str(exc)[:240]})
        return

    while True:
        command = commands.get()
        if command is None:
            return
        request_id, method, args = command
        try:
            if kind == "servo_state" and (method != "GetState" or args):
                raise ValueError("servo_state is read-only")
            if kind in ("sport", "servo_state") and method == "GetState":
                state = {}
                code = client.GetState(state)
                result = (code, state)
            else:
                result = getattr(client, method)(*args)
            results.put({"request_id": request_id, "result": result})
        except Exception as exc:
            results.put({"request_id": request_id, "error": str(exc)[:240]})


class _RpcChannel:
    _read_only = False

    def __init__(self, interface, kind, timeout):
        context = multiprocessing.get_context("spawn")
        self._read_only = kind == "servo_state"
        self._pending_read = None
        self._commands = context.Queue()
        self._results = context.Queue()
        self._process = context.Process(
            target=_serve,
            args=(self._commands, self._results, interface, kind),
            daemon=True,
        )
        self._process.start()
        self._lock = threading.Lock()
        self._timeout = timeout
        self._startup_error = None
        self._last_error = {}
        self._next_request_id = 0
        try:
            result = self._results.get(timeout=8)
            self._startup_error = result.get("startup_error")
        except Exception:
            self._startup_error = f"{kind} RPC worker did not become ready"

    def call(self, method, *args):
        fallback = (3104, {}) if method == "GetState" else 3104
        if self._startup_error:
            return fallback
        if self._read_only and (method != "GetState" or args):
            return fallback
        with self._lock:
            # Never queue more reads behind a stalled worker. A late reply
            # only frees the slot; it cannot establish current posture.
            if self._read_only and self._pending_read is not None:
                try:
                    previous = self._results.get_nowait()
                except (queue.Empty, OSError, EOFError):
                    return fallback
                if previous.get("request_id") != self._pending_read:
                    return fallback
                self._pending_read = None
            self._next_request_id += 1
            request_id = self._next_request_id
            self._commands.put((request_id, method, args))
            if self._read_only:
                self._pending_read = request_id
            deadline = time.monotonic() + self._timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    self._report_error(method, "timeout")
                    return fallback
                try:
                    result = self._results.get(timeout=remaining)
                except Exception:
                    self._report_error(method, "timeout")
                    return fallback
                # A timed-out request may finish after the caller has moved
                # on. Never let that late result satisfy a newer call.
                if result.get("request_id") != request_id:
                    continue
                self._pending_read = None
                break
        if "error" in result:
            self._report_error(method, result["error"])
            return fallback
        return result["result"]

    def _report_error(self, method, message):
        now = time.monotonic()
        previous = self._last_error.get(method, 0.0)
        if now - previous >= 10.0:
            print(f"[as2w-rpc] {method} failed: {message[:160]}", flush=True)
            self._last_error[method] = now

    def stop(self):
        try:
            self._commands.put(None)
            self._process.join(timeout=1.0)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1.0)
        except Exception:
            pass


class RpcProxy:
    SPORT_SDK_TIMEOUT_S = 5.0
    SPORT_TIMEOUT_S = 7.0
    # One nominal 10 Hz frame per SDK wait, one Navi TTL for the caller.
    # These are refusal budgets, not measured braking times.
    SERVO_STATE_SDK_TIMEOUT_S = .1
    SERVO_STATE_TIMEOUT_S = .2

    def __init__(self, network_interface=""):
        self._interface = network_interface
        self._servo_state = None
        self._sport = _RpcChannel(network_interface, "sport", self.SPORT_TIMEOUT_S)
        # The speaker card has its own verified backend. Keep LED refreshes in
        # a separate audio client so they cannot delay either locomotion RPCs
        # or speaker PCM delivery.
        self._audio_led = _RpcChannel(network_interface, "audio_led", 4.0)

    def open_servo_reader(self):
        """Called during bundle construction only if loco_servo is registered."""
        if self._servo_state is None:
            self._servo_state = _RpcChannel(
                self._interface, "servo_state", self.SERVO_STATE_TIMEOUT_S)
        return self._servo_state

    def call(self, method, *args):
        return self._sport.call(method, *args)

    def __getattr__(self, name):
        return lambda *args: self.call(name, *args)

    def Audio_LedControl(self, red, green, blue):
        return self._audio_led.call("LedControl", red, green, blue)

    def stop(self):
        if self._servo_state is not None:
            self._servo_state.stop()
        self._audio_led.stop()
        self._sport.stop()
