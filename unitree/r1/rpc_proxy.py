"""
rpc_proxy.py — Subprocess proxy for all CycloneDDS RPC clients.

The driver process has many threads (ROS2 executor, camera capture, mic capture, etc.)
causing severe GIL contention. CycloneDDS listener callbacks (which need the GIL) get
starved, so RPC responses arrive >5s late or timeout entirely.

Running RPC calls in a subprocess with minimal threads avoids this entirely.
Proven to work in <1s by standalone test (docker exec).
"""

from copy import copy
import multiprocessing
import threading
import time
from queue import Full
from types import SimpleNamespace


# Finite walls for the active servo's IPC and SDK response waits. The worker
# checks queue admission independently so a timed-out request cannot start late.
# 100 ms includes waiting for a reply. A fresh 200 ms velocity lease leaves
# at most 50 ms *before* sending, since at least 150 ms must still remain.
SERVO_RPC_S = .1
SERVO_SDK_S = .05


def _rpc_worker(cmd_queue: multiprocessing.Queue, result_queue: multiprocessing.Queue,
                network_iface: str, auxiliary=None):
    """One loco client and one ordered queue for all chassis commands."""
    # Spawned child: fresh interpreter, does not inherit the parent's sys.stdout.
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError:
        pass

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.h2.loco.h2_loco_client import LocoClient
    from unitree_sdk2py.r1.arm.r1_arm_client import ArmClient
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

    ChannelFactoryInitialize(0, network_iface)

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()

    arm = ArmClient()
    arm.SetTimeout(10.0)
    arm.Init()

    audio = AudioClient()
    audio.SetTimeout(10.0)
    audio.Init()

    time.sleep(0.5)
    print("[RpcWorker] ready", flush=True)

    clients = {"arm": arm, "audio": audio}
    if auxiliary is None:
        _serve(cmd_queue, result_queue, {**clients, "loco": loco})
        return
    # Optional when the streaming chassis is enabled: a long audio/arm RPC
    # must not occupy the StopMove queue. Never split the chassis writers.
    clients["status"] = _status_reader(loco)
    worker = threading.Thread(target=_serve, args=(*auxiliary, clients), daemon=True)
    worker.start()
    try:
        _serve(cmd_queue, result_queue, {"loco": loco})
    finally:
        worker.join(timeout=1.)


def _status_reader(loco):
    # The bundled SDK stores its scalar timeout on ClientBase, and DDS and
    # the locked request-id table on its stub. Share the latter without
    # inheriting temporary servo timeouts or opening another DDS client.
    # The auxiliary worker gets only the ordinary read, never a motion API.
    return SimpleNamespace(GetFsmId=copy(loco).GetFsmId)


def _serve(cmd_queue, result_queue, clients):
    servo_client = None
    while True:
        try:
            cmd = cmd_queue.get()
        except Exception:
            break
        if cmd is None:
            break

        client_name = cmd.get("client")  # "loco", "status", "arm", or "audio"
        method = cmd.get("method")
        args = cmd.get("args", [])
        kwargs = cmd.get("kwargs", {})
        seq = cmd.get("seq")

        try:
            client = clients[client_name]

            # Special: FSM sequence execution (runs entirely in subprocess, no GIL)
            if method == "__run_fsm_sequence":
                steps_spec, interval, step_timeout, settle_delay = args
                completed = []
                # Every distinct FSM value seen while waiting, per step. The caller
                # uses it to tell a controlled transition from a fall: a healthy
                # standup2lie passes through 702 for ~6s, lie2standup through 701 for
                # ~3s, so arriving at the target without them means the robot did not
                # move through the posture.
                fsm_seen: dict = {}
                t_seq = time.monotonic()
                code0, fsm0 = client.GetFsmId()
                print(f"[RpcWorker] fsm_sequence start: steps={[s[2] for s in steps_spec]} "
                      f"fsm_now={fsm0} (code={code0}) interval={interval}s "
                      f"step_timeout={step_timeout}s settle={settle_delay}s", flush=True)
                for method_name, target_fsm, step_name in steps_spec:
                    fn = getattr(client, method_name)
                    t_step = time.monotonic()
                    print(f"[RpcWorker] fsm_step '{step_name}': calling {method_name}() "
                          f"target_fsm={target_fsm}", flush=True)
                    ret = fn()
                    print(f"[RpcWorker] fsm_step '{step_name}': {method_name}() -> ret={ret} "
                          f"({time.monotonic() - t_step:.2f}s)", flush=True)
                    if ret != 0:
                        print(f"[RpcWorker] fsm_step '{step_name}': FAILED, aborting sequence",
                              flush=True)
                        result_queue.put({"seq": seq, "result": {
                            "error": f"Step '{step_name}' failed: code={ret}",
                            "step": step_name, "completed": completed,
                            "fsm_seen": fsm_seen}})
                        break  # abort sequence on failure
                    # Poll FSM until target reached or timeout
                    elapsed = 0.0
                    ok = False
                    seen = fsm_seen.setdefault(step_name, [])
                    while elapsed < step_timeout:
                        time.sleep(interval)
                        elapsed += interval
                        code, fsm_id = client.GetFsmId()
                        if code == 0 and fsm_id not in seen:
                            seen.append(fsm_id)
                        print(f"[RpcWorker] fsm_step '{step_name}': poll t={elapsed:.1f}s "
                              f"fsm={fsm_id} (code={code}) want={target_fsm}", flush=True)
                        if code == 0 and fsm_id == target_fsm:
                            ok = True
                            break
                    if not ok:
                        _, current = client.GetFsmId()
                        print(f"[RpcWorker] fsm_step '{step_name}': TIMEOUT after {elapsed:.1f}s, "
                              f"fsm={current} want={target_fsm}", flush=True)
                        result_queue.put({"seq": seq, "result": {
                            "error": f"Timeout '{step_name}' (expected={target_fsm}, got={current})",
                            "step": step_name, "fsm_id": current, "completed": completed,
                            "fsm_seen": fsm_seen}})
                        break  # abort sequence on timeout
                    completed.append(step_name)
                    # Wait for physical motion to settle before next step
                    print(f"[RpcWorker] fsm_step '{step_name}': reached target in {elapsed:.1f}s "
                          f"(saw {seen}), settling {settle_delay}s", flush=True)
                    time.sleep(settle_delay)
                else:
                    # Only reached if loop completed without break (all steps succeeded)
                    # Report the FSM we actually measure, not the target we aimed at --
                    # otherwise "completed" carries no evidence about the real robot.
                    code_f, fsm_final = client.GetFsmId()
                    print(f"[RpcWorker] fsm_sequence done: steps={completed} "
                          f"fsm_final={fsm_final} (code={code_f}) target={steps_spec[-1][1]} "
                          f"total={time.monotonic() - t_seq:.2f}s", flush=True)
                    result_queue.put({"seq": seq, "result": {
                        "ret": 0, "steps": completed,
                        "fsm_id": fsm_final if code_f == 0 else steps_spec[-1][1],
                        "fsm_target": steps_spec[-1][1],
                        "fsm_measured": code_f == 0,
                        "fsm_seen": fsm_seen,
                        "elapsed_s": round(time.monotonic() - t_seq, 2)}})
                continue  # next cmd

            if cmd.get("servo"):
                # Keep the ordinary timeout intact even on failure. Reuse one
                # servo view so its SDK failure counters survive between calls.
                # Both use the same DDS stub and serialized chassis queue.
                if client_name != "loco":
                    raise ValueError("servo calls require the chassis queue")
                if servo_client is None:
                    stream = copy(client)
                    stream.SetTimeout(SERVO_SDK_S)
                    servo_client = stream
                client = servo_client
            fn = getattr(client, method)
            now = time.monotonic()
            if now >= cmd.get("admit_by", float("inf")):
                raise TimeoutError("command expired in RPC queue")
            deadline = cmd.get("deadline")
            if deadline is not None:
                remaining = min(args[3], deadline - now)
                if not 0 < cmd.get("minimum", 0.) <= remaining:
                    raise TimeoutError("servo lease expired or too short in RPC queue")
                args = (*args[:3], remaining)
            result = fn(*args, **kwargs)
            result_queue.put({"seq": seq, "result": result})
        except Exception as e:
            print(f"[RpcWorker] {client_name}.{method} raised: {e}", flush=True)
            result_queue.put({"seq": seq, "error": str(e)})



class _Channel:
    def __init__(self, commands, results):
        self._cmd_q, self._result_q = commands, results
        self._lock = threading.Lock()
        self._seq = 0
        self._full_count = self._timeout_count = self._stale_count = 0


class RpcProxy(_Channel):
    """Proxy that forwards RPC calls to a subprocess, avoiding GIL contention."""

    def __init__(self, network_iface: str = "eth0", *, isolate_chassis=False):
        ctx = multiprocessing.get_context("spawn")
        # A disarmed or stalled SDK must not accumulate a backlog of retries.
        # Calls are serial, with room for a stop behind a timed-out request.
        super().__init__(ctx.Queue(maxsize=2), ctx.Queue())
        self._aux = None
        self._closed = False
        auxiliary = None
        if isolate_chassis:
            auxiliary = ctx.Queue(maxsize=2), ctx.Queue()
            self._aux = _Channel(*auxiliary)
        self._proc = ctx.Process(
            target=_rpc_worker,
            args=(self._cmd_q, self._result_q, network_iface, auxiliary),
            daemon=True,
        )
        try:
            self._proc.start()
        except Exception:
            self.stop()
            raise

    def _call(self, client: str, method: str, *args, timeout: float = 15.0,
              deadline: float | None = None, minimum=None, servo=False, **kwargs):
        channel = self._aux if self._aux is not None and client != "loco" else self
        t_want = time.monotonic()
        # Ordinary moves and explicit stops keep their regular SDK timeout.
        # The worker must not start them once the caller's wait has expired.
        budget = SERVO_RPC_S if servo else None
        ordinary_motion = client == "loco" and method in ("Move", "SetVelocity", "StopMove")
        if not servo and (ordinary_motion or client == "status"):
            budget = timeout
        if not channel._lock.acquire(timeout=budget if budget is not None else -1):
            return None
        try:
            if self._closed or (getattr(self, "_proc", None) and not self._proc.is_alive()):
                return None
            waited = time.monotonic() - t_want
            if waited > 0.5:
                print(f"[RpcProxy] {client}.{method} waited {waited:.2f}s for the RPC lock",
                      flush=True)
            admit_by = t_want + budget if budget is not None else float("inf")
            if time.monotonic() >= admit_by:
                return None
            if deadline is not None and not 0 < minimum <= deadline - time.monotonic():
                return None
            channel._seq += 1
            seq = channel._seq
            try:
                channel._cmd_q.put_nowait({
                    "client": client, "method": method, "args": args,
                    "kwargs": kwargs, "seq": seq, "deadline": deadline,
                    "minimum": minimum, "servo": servo, "admit_by": admit_by,
                })
            except Full:
                channel._full_count += 1
                count = channel._full_count
                if count == 1 or count % 100 == 0:
                    print(f"[RpcProxy] queue full: {client}.{method} not enqueued "
                          f"(seq={seq}, occurrence={count})", flush=True)
                return None
            channel._full_count = 0
            t0 = time.monotonic()
            if budget is not None:
                timeout = admit_by - t0
            saw_stale = False
            while True:
                remaining = timeout - (time.monotonic() - t0)
                if remaining <= 0:
                    # The command is still in flight. Its reply will land in the queue
                    # later and would be handed to the *next* caller, desyncing every
                    # subsequent call by one -- which silently corrupts GetFsmId() and
                    # therefore the "don't damp while standing" guard. The seq tag lets
                    # the next caller drop it instead.
                    channel._timeout_count += 1
                    count = channel._timeout_count
                    if count == 1 or count % 100 == 0:
                        print(f"[RpcProxy] {client}.{method} TIMEOUT after {timeout:.1f}s "
                              f"(seq={seq}, occurrence={count}); its late reply will be discarded",
                              flush=True)
                    return None
                try:
                    r = channel._result_q.get(timeout=remaining)
                except Exception:
                    continue  # re-check the deadline
                r_seq = r.get("seq")
                if r_seq != seq:
                    saw_stale = True
                    channel._stale_count += 1
                    count = channel._stale_count
                    if count == 1 or count % 100 == 0:
                        print(f"[RpcProxy] discarding stale reply seq={r_seq} "
                              f"while waiting for seq={seq} (occurrence={count})", flush=True)
                    continue
                channel._timeout_count = 0
                if not saw_stale:
                    channel._stale_count = 0
                break
            if "error" in r:
                print(f"[RpcProxy] {client}.{method} error: {r['error']}", flush=True)
                return None  # caller handles based on method type
            return r["result"]
        finally:
            channel._lock.release()


    def _call_code(self, client: str, method: str, *args, **kwargs) -> int:
        """For methods that return a single int code."""
        result = self._call(client, method, *args, **kwargs)
        if result is None:
            return 3104
        return result

    def _call_tuple(self, client: str, method: str, *args, **kwargs):
        """For methods that return (code, data) tuple."""
        result = self._call(client, method, *args, **kwargs)
        if result is None:
            return 3104, None
        return result

    def stop(self):
        if self._closed:
            return
        self._closed = True
        channels = [self] if self._aux is None else [self._aux, self]
        try:
            if self._proc.is_alive():
                for channel in channels:
                    try:
                        channel._cmd_q.put(None, timeout=.1)
                    except Full:
                        print("[RpcProxy] command queue stalled during shutdown", flush=True)
                self._proc.join(timeout=3)
                if self._proc.is_alive():
                    print("[RpcProxy] worker did not exit, chassis stop unconfirmed", flush=True)
                    self._proc.terminate()
                    self._proc.join(timeout=1)
        finally:
            for channel in channels:
                for q in (channel._cmd_q, channel._result_q):
                    q.cancel_join_thread()
                    q.close()

    # ── LocoClient interface (sport service — legs) ───────────────────────────

    def RunFsmSequence(self, steps: list, interval: float = 1.0, step_timeout: float = 15.0,
                       settle_delay: float = 2.0):
        """Run FSM sequence entirely in subprocess (no GIL contention in main process).
        steps = [(method_name, target_fsm_id, step_name), ...]
        settle_delay = seconds to wait after FSM confirms state change (physical stabilization).
        Returns dict with {ret, steps, fsm_id} on success or {error, step} on failure."""
        outer_timeout = len(steps) * (step_timeout + settle_delay + 5) + 10
        return self._call("loco", "__run_fsm_sequence", steps, interval, step_timeout, settle_delay,
                          timeout=outer_timeout)

    def GetFsmId(self):
        return self._call_tuple("loco", "GetFsmId")

    def GetFsmIdForQuery(self):
        if self._aux is None:
            return self.GetFsmId()
        return self._call_tuple("status", "GetFsmId")

    def SetFsmId(self, fsm_id: int):
        return self._call_code("loco", "SetFsmId", fsm_id)

    def SetVelocity(self, vx: float, vy: float, omega: float, duration: float = 1.0):
        return self._call_code("loco", "SetVelocity", vx, vy, omega, duration)

    def GetFsmIdForServo(self):
        return self._call_tuple("loco", "GetFsmId", servo=True)

    def StopMoveForServo(self):
        return self._call_code("loco", "StopMove", servo=True)

    def SetVelocityBefore(self, vx, vy, omega, duration, *, deadline, minimum):
        """deadline and admit_by use the same host's Linux CLOCK_MONOTONIC
        in both processes. Neither timestamp is a Unix time or sent to R1.
        """
        return self._call_code("loco", "SetVelocity", vx, vy, omega, duration,
                               deadline=deadline, minimum=minimum, servo=True)

    def Damp(self):
        return self._call_code("loco", "Damp")

    def Stance(self):
        return self._call_code("loco", "Stance")

    def Start(self):
        return self._call_code("loco", "Start")

    def Lie2StandUp(self):
        return self._call_code("loco", "Lie2StandUp")

    def StandUp2Lie(self):
        return self._call_code("loco", "StandUp2Lie")

    def ZeroTorque(self):
        return self._call_code("loco", "ZeroTorque")

    def StopMove(self):
        return self._call_code("loco", "StopMove")

    def Move(self, vx: float, vy: float, vyaw: float, continous_move: bool = False):
        return self._call_code("loco", "Move", vx, vy, vyaw, continous_move)

    # ── ArmClient interface (arm service — hands) ─────────────────────────────

    def ArmEnable(self):
        return self._call_tuple("arm", "Enable")

    def ArmRelease(self):
        return self._call_tuple("arm", "Release")

    def ArmListActions(self):
        return self._call_tuple("arm", "ListActions")

    def ArmExecuteById(self, action_id: int):
        return self._call_tuple("arm", "ExecuteById", action_id)

    def ArmExecuteByName(self, action_name: str):
        return self._call_tuple("arm", "ExecuteByName", action_name)

    def ArmStop(self):
        return self._call_tuple("arm", "Stop")

    def ArmGetStatus(self):
        return self._call_tuple("arm", "GetStatus")

    # ── AudioClient interface ─────────────────────────────────────────────────

    def TtsMaker(self, text: str, speaker_id: int):
        return self._call_code("audio", "TtsMaker", text, speaker_id)

    def GetVolume(self):
        return self._call_tuple("audio", "GetVolume")

    def SetVolume(self, volume: int):
        return self._call_code("audio", "SetVolume", volume)

    def LedControl(self, R: int, G: int, B: int):
        return self._call_code("audio", "LedControl", R, G, B)

    def PlayStream(self, app_name: str, stream_id: str, pcm_data: bytes):
        return self._call_tuple("audio", "PlayStream", app_name, stream_id, pcm_data)

    def PlayStop(self, app_name: str):
        return self._call_code("audio", "PlayStop", app_name)
