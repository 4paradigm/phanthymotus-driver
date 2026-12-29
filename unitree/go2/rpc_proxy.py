"""
rpc_proxy.py — Subprocess proxy for all CycloneDDS RPC clients (Go2).

The driver process has many threads (ROS2 executor, camera capture, mic capture, etc.)
causing severe GIL contention. CycloneDDS listener callbacks (which need the GIL) get
starved, so RPC responses arrive >5s late or timeout entirely.

Separate subprocesses keep RPC callbacks away from the driver's busy threads.
Sport has its own worker so slow calls such as snapshots cannot delay Move or
StopMove. All other clients share a second worker.
"""

from collections import deque
import multiprocessing
import queue
import threading
import time


DEFAULT_RPC_TIMEOUT_S = 15.0


def _next_command(cmd_queue, pending):
    """Pop the next command after draining already-queued items into `pending`.

    Draining into a worker-local deque lets the worker check whether a newer
    command is waiting without calling `multiprocessing.Queue.empty()`, which
    Python documents as unreliable.
    """
    if not pending:
        pending.append(cmd_queue.get())
    while True:
        try:
            pending.append(cmd_queue.get_nowait())
        except queue.Empty:
            break
    return pending.popleft()


def _execute_rpc(client, cmd, has_newer=False):
    """Run one SDK method and return its paired reply."""
    method = cmd.get("method")
    if cmd["client"] == "sport":
        remaining = cmd["deadline"] - time.monotonic()
        if remaining <= 0:
            # Never drop an emergency Damp behind later commands; coalesce expired
            # StopMove only when another command is already queued behind it.
            if method != "Damp" and (method != "StopMove" or has_newer):
                return {"id": cmd["id"], "error": "request expired", "expired": True}
            timeout = 0.5
        else:
            timeout = max(0.05, min(10.0, remaining))
        client.SetTimeout(timeout)

    result = getattr(client, method)(*cmd.get("args", []), **cmd.get("kwargs", {}))
    return {"id": cmd["id"], "result": result}


def _rpc_worker(cmd_queue: multiprocessing.Queue, result_queue: multiprocessing.Queue,
                network_iface: str, lane: str):
    """Process one lane of RPC commands sequentially.

    Deadlines use the parent's time.monotonic() values, so the worker must run
    on the same host.
    """
    # Spawned child: fresh interpreter, does not inherit the parent's sys.stdout.
    from common import logsafe
    logsafe.install(check_fd=False)
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(0, network_iface)

    def _init(client, timeout=10.0):
        client.SetTimeout(timeout)
        client.Init()
        return client

    if lane == "sport":
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        clients = {"sport": _init(SportClient())}
    else:
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient
        from unitree_sdk2py.go2.vui.vui_client import VuiClient
        from unitree_sdk2py.go2.video.video_client import VideoClient
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
        from unitree_sdk2py.a2.audio.audio_client import AudioClient

        clients = {
            "obstacles_avoid": _init(ObstaclesAvoidClient()),
            "vui": _init(VuiClient()),
            "video": _init(VideoClient()),
            "motion_switcher": _init(MotionSwitcherClient(), 5.0),
            "audio": _init(AudioClient()),
        }

        # AudioHub megaphone publisher (in subprocess to avoid GIL issues in main process)
        from unitree_sdk2py.idl.unitree_api.msg.dds_ import (
            Request_, RequestHeader_, RequestIdentity_, RequestLease_, RequestPolicy_,
        )
        audiohub_pub = ChannelPublisher("rt/api/audiohub/request", Request_)
        audiohub_pub.Init()

        def _audiohub_send(api_id, parameter_dict):
            import json as _json
            identity = RequestIdentity_(id=int(time.time() * 1000) % 2147483648, api_id=api_id)
            lease = RequestLease_(id=0)
            policy = RequestPolicy_(priority=0, noreply=False)
            header = RequestHeader_(identity=identity, lease=lease, policy=policy)
            req = Request_(header=header, parameter=_json.dumps(parameter_dict), binary=[])
            audiohub_pub.Write(req)

        clients["audiohub"] = _audiohub_send

    time.sleep(0.5)
    print(f"[RpcWorker] ready (Go2: {', '.join(clients)})", flush=True)

    pending = deque()
    while True:
        try:
            cmd = _next_command(cmd_queue, pending)
        except Exception:
            break
        if cmd is None:
            break

        has_newer = any(item is not None for item in pending)
        request_id = cmd["id"]
        client_name = cmd.get("client")

        try:
            client = clients.get(client_name)
            if client is None:
                result_queue.put({"id": request_id, "error": f"unknown client: {client_name}"})
                continue

            # Special handling for audiohub commands
            if client_name == "audiohub":
                args = cmd.get("args", [])
                kwargs = cmd.get("kwargs", {})
                api_id = args[0] if args else kwargs.get("api_id", 0)
                param = args[1] if len(args) > 1 else kwargs.get("param", {})
                if api_id == 4003 and isinstance(param, bytes):
                    # Megaphone upload: param is raw WAV data, handle chunking here
                    import base64 as _b64
                    wav_data = param
                    b64_data = _b64.b64encode(wav_data).decode('utf-8')
                    chunk_size = 4096
                    chunks = [b64_data[i:i+chunk_size] for i in range(0, len(b64_data), chunk_size)]
                    total = len(chunks)
                    for i, chunk in enumerate(chunks, 1):
                        client(4003, {
                            "current_block_size": len(chunk),
                            "block_content": chunk,
                            "current_block_index": i,
                            "total_block_number": total,
                        })
                        time.sleep(0.01)
                else:
                    client(api_id, param)
                result_queue.put({"id": request_id, "result": 0})
                continue

            result_queue.put(_execute_rpc(client, cmd, has_newer=has_newer))
        except Exception as e:
            result_queue.put({"id": request_id, "error": str(e)})


class _RpcLane:
    """One worker with its own queues and one caller at a time."""

    def __init__(self, ctx, network_iface: str, lane: str):
        self._cmd_q = ctx.Queue()
        self._result_q = ctx.Queue()
        self._proc = ctx.Process(
            target=_rpc_worker,
            args=(self._cmd_q, self._result_q, network_iface, lane),
            daemon=True,
        )
        self._proc.start()
        self._lock = threading.Lock()
        self._request_id = 0

    def _call(self, client: str, method: str, *args, timeout: float = DEFAULT_RPC_TIMEOUT_S, **kwargs):
        lock_timeout = kwargs.pop("_lock_timeout", None)
        # A short timeout covers lock wait and RPC, so set the deadline before acquiring.
        # Default calls wait indefinitely for the lock and time only the RPC.
        if timeout < DEFAULT_RPC_TIMEOUT_S or lock_timeout is not None:
            deadline = time.monotonic() + timeout
            wait = timeout if lock_timeout is None else min(timeout, lock_timeout)
            if not self._lock.acquire(timeout=wait):
                return None
        else:
            self._lock.acquire()
            deadline = time.monotonic() + timeout
        try:
            self._request_id += 1
            # Linux CLOCK_MONOTONIC is system-wide, so the worker can compare this deadline.
            self._cmd_q.put({"id": self._request_id, "client": client, "method": method,
                             "args": args, "kwargs": kwargs, "deadline": deadline})
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                try:
                    r = self._result_q.get(timeout=remaining)
                except Exception:
                    return None
                # A timed-out call can still finish in the worker.
                if r["id"] == self._request_id:
                    break
            if "error" in r:
                if not r.get("expired"):
                    print(f"[RpcProxy] {client}.{method} error: {r['error']}", flush=True)
                return None
            return r["result"]
        finally:
            self._lock.release()


class RpcProxy:
    """Keep sport RPCs independent of all other SDK calls."""

    def __init__(self, network_iface: str = "eth0"):
        ctx = multiprocessing.get_context("spawn")
        self._sport = _RpcLane(ctx, network_iface, "sport")
        self._other = _RpcLane(ctx, network_iface, "other")

    def _call(self, client: str, method: str, *args, timeout: float = DEFAULT_RPC_TIMEOUT_S, **kwargs):
        lane = self._sport if client == "sport" else self._other
        return lane._call(client, method, *args, timeout=timeout, **kwargs)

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

    def _call_binary(self, client: str, method: str, *args, **kwargs):
        """For methods that return binary data (e.g. video frames)."""
        result = self._call(client, method, *args, **kwargs)
        return result

    def stop(self):
        # Signal both workers before waiting for either to finish.
        lanes = (self._sport, self._other)
        for lane in lanes:
            try:
                lane._cmd_q.put(None)
            except Exception:
                pass
        for lane in lanes:
            try:
                lane._proc.join(timeout=3)
            except Exception:
                pass

    # ── SportClient interface ─────────────────────────────────────────────────

    def Damp(self):
        return self._call_code("sport", "Damp")

    def BalanceStand(self):
        return self._call_code("sport", "BalanceStand")

    def StopMove(self, timeout: float = DEFAULT_RPC_TIMEOUT_S):
        # Keep the historical bounded 15 s default while other default calls
        # acquire the queue lock without a timeout.
        return self._call_code("sport", "StopMove", timeout=timeout, _lock_timeout=timeout)

    def StandUp(self):
        return self._call_code("sport", "StandUp")

    def StandDown(self):
        return self._call_code("sport", "StandDown")

    def RecoveryStand(self):
        return self._call_code("sport", "RecoveryStand")

    def Euler(self, roll: float, pitch: float, yaw: float):
        return self._call_code("sport", "Euler", roll, pitch, yaw)

    def Move(self, vx: float, vy: float, vyaw: float, timeout: float = DEFAULT_RPC_TIMEOUT_S):
        return self._call_code("sport", "Move", vx, vy, vyaw, timeout=timeout)

    def Sit(self):
        return self._call_code("sport", "Sit")

    def RiseSit(self):
        return self._call_code("sport", "RiseSit")

    def SpeedLevel(self, level: int):
        return self._call_code("sport", "SpeedLevel", level)

    def Hello(self):
        return self._call_code("sport", "Hello")

    def Stretch(self):
        return self._call_code("sport", "Stretch")

    def Content(self):
        return self._call_code("sport", "Content")

    def Heart(self):
        return self._call_code("sport", "Heart")

    def Dance1(self):
        return self._call_code("sport", "Dance1")

    def Dance2(self):
        return self._call_code("sport", "Dance2")

    def SwitchJoystick(self, on: bool):
        return self._call_code("sport", "SwitchJoystick", on)

    def Pose(self, flag: bool):
        return self._call_code("sport", "Pose", flag)

    def Scrape(self):
        return self._call_code("sport", "Scrape")

    def FrontFlip(self):
        return self._call_code("sport", "FrontFlip")

    def FrontJump(self):
        return self._call_code("sport", "FrontJump")

    def FrontPounce(self):
        return self._call_code("sport", "FrontPounce")

    def LeftFlip(self):
        return self._call_code("sport", "LeftFlip")

    def BackFlip(self):
        return self._call_code("sport", "BackFlip")

    def HandStand(self, flag: bool):
        return self._call_code("sport", "HandStand", flag)

    def FreeWalk(self):
        return self._call_code("sport", "FreeWalk")

    def FreeBound(self, flag: bool):
        return self._call_code("sport", "FreeBound", flag)

    def FreeJump(self, flag: bool):
        return self._call_code("sport", "FreeJump", flag)

    def FreeAvoid(self, flag: bool):
        return self._call_code("sport", "FreeAvoid", flag)

    def ClassicWalk(self, flag: bool):
        return self._call_code("sport", "ClassicWalk", flag)

    def WalkUpright(self, flag: bool):
        return self._call_code("sport", "WalkUpright", flag)

    def CrossStep(self, flag: bool):
        return self._call_code("sport", "CrossStep", flag)

    def StaticWalk(self):
        return self._call_code("sport", "StaticWalk")

    def TrotRun(self):
        return self._call_code("sport", "TrotRun")

    def EconomicGait(self):
        return self._call_code("sport", "EconomicGait")

    def AutoRecoverySet(self, enabled: bool):
        return self._call_code("sport", "AutoRecoverySet", enabled)

    def AutoRecoveryGet(self):
        return self._call_tuple("sport", "AutoRecoveryGet")

    def SwitchAvoidMode(self):
        return self._call_code("sport", "SwitchAvoidMode")

    # ── ObstaclesAvoidClient interface ────────────────────────────────────────

    def OA_SwitchSet(self, on: bool):
        return self._call_code("obstacles_avoid", "SwitchSet", on)

    def OA_SwitchGet(self):
        return self._call_tuple("obstacles_avoid", "SwitchGet")

    def OA_Move(self, vx: float, vy: float, vyaw: float):
        return self._call_code("obstacles_avoid", "Move", vx, vy, vyaw)

    def OA_MoveToAbsolutePosition(self, x: float, y: float, yaw: float):
        return self._call_code("obstacles_avoid", "MoveToAbsolutePosition", x, y, yaw)

    def OA_MoveToIncrementPosition(self, x: float, y: float, yaw: float):
        return self._call_code("obstacles_avoid", "MoveToIncrementPosition", x, y, yaw)

    def OA_UseRemoteCommandFromApi(self, flag: bool):
        return self._call_code("obstacles_avoid", "UseRemoteCommandFromApi", flag)

    # ── VuiClient interface ───────────────────────────────────────────────────

    def Vui_SetVolume(self, level: int):
        return self._call_code("vui", "SetVolume", level)

    def Vui_GetVolume(self):
        return self._call_tuple("vui", "GetVolume")

    def Vui_SetBrightness(self, level: int):
        return self._call_code("vui", "SetBrightness", level)

    def Vui_GetBrightness(self):
        return self._call_tuple("vui", "GetBrightness")

    def Vui_SetSwitch(self, enable: int):
        return self._call_code("vui", "SetSwitch", enable)

    def Vui_GetSwitch(self):
        return self._call_tuple("vui", "GetSwitch")

    # ── VideoClient interface ─────────────────────────────────────────────────

    def Video_GetImageSample(self):
        return self._call_binary("video", "GetImageSample")

    # ── MotionSwitcherClient interface ────────────────────────────────────────

    def MSC_CheckMode(self):
        return self._call_tuple("motion_switcher", "CheckMode")

    def MSC_SelectMode(self, name: str):
        return self._call_tuple("motion_switcher", "SelectMode", name)

    def MSC_ReleaseMode(self):
        return self._call_tuple("motion_switcher", "ReleaseMode")

    # ── AudioClient interface ─────────────────────────────────────────────────

    def Audio_PlayStream(self, app_name: str, stream_id: str, pcm_data: bytes):
        return self._call("audio", "PlayStream", app_name, stream_id, pcm_data, timeout=5.0)

    def Audio_PlayStop(self, app_name: str):
        return self._call_code("audio", "PlayStop", app_name)

    # ── AudioHub interface (megaphone) ────────────────────────────────────────

    def AudioHub_Send(self, api_id: int, param):
        """Send an audiohub command via DDS Request_ in the subprocess.
        For api_id=4003, param can be raw WAV bytes (subprocess handles chunking).
        """
        return self._call("audiohub", "_", api_id, param, timeout=10.0)
