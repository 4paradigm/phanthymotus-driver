"""iNex body control session for the Helios waist card."""

from __future__ import annotations

import asyncio
import concurrent.futures
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import socket
import sys
import threading
import time
from urllib.parse import urlsplit

import aiohttp


PART = 0
BODY_AXES = 4
FEEDBACK_GROUP = "waist"
PLAN_GROUP = "body"
POWER_BIT = 1 << 2
POWER_GROUP = 3
ALLOWED_ROBOT_MODES = (3, 4)
SYSTEM, PLAN, ESTOP, JOINT = (
    "robot/system_status",
    "plan/status",
    "safety/estop_status",
    "joint/state",
)
TOPICS = (SYSTEM, PLAN, ESTOP, JOINT)
STATIONARY_DEG_S = 0.1
# The vendor iNex server can take several seconds to acknowledge session/release
# on the real robot. Keep this generous but bounded; the caller's close() budget
# is larger still so the inner lease RPC never races the outer wait.
LEASE_RELEASE_TIMEOUT_S = 12
RESOURCE_CLOSE_TIMEOUT_S = 1
CANCEL_SETTLE_TIMEOUT_S = 15
SAFE_STOP_TIMEOUT_S = 4.0


class WaistNotReady(RuntimeError):
    pass


class WaistMotionCancelled(RuntimeError):
    """Motion was never started, or stop/queue cleanup completed successfully."""


@dataclass(frozen=True)
class WaistFeedback:
    sequence: int
    received_at: float
    stamp: float
    angles_deg: tuple
    speeds_deg_s: tuple
    state: str
    powered: bool
    robot_mode: int
    estop: int
    system_state: int
    planner_state: int
    global_active: int
    not_ready: str | None


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _integer(value, name):
    if type(value) is not int:
        raise RuntimeError(f"invalid iNex {name}")
    return value


def _axes(values, name):
    if not isinstance(values, list) or len(values) != BODY_AXES or not all(map(_finite, values)):
        raise RuntimeError(f"invalid iNex {name}")
    return tuple(float(v) for v in values)


def _validate_url(url):
    parts = urlsplit(url)
    if parts.scheme not in ("ws", "wss") or not parts.hostname:
        raise ValueError("state_url must be a ws:// or wss:// URL")
    return url


class InexWaistSession:
    def __init__(self):
        self.socket = None
        self.client = None
        self.lock = asyncio.Lock()
        self.messages = {}
        self.serial = 0
        self.sequence = 0
        self.owned = False
        self.keepalive = None
        self.lease_error = None
        self.native = None
        self.native_reader = None
        self.native_writer = None

    async def open(self, url, *, acquire, sdk_root, machine_id_file):
        self.client = aiohttp.ClientSession()
        self.socket = await asyncio.wait_for(
            self.client.ws_connect(url, max_msg_size=256 * 1024), 3
        )
        await self.socket.send_json(
            {"jsonrpc": "2.0", "method": "subscribe", "params": list(TOPICS)}
        )
        await self.sample()
        if acquire:
            reply = await self.rpc(
                "session/acquire",
                {"name": "Motus Helios Waist", "force": False},
                lease=False,
            )
            if reply.get("mine") is not True:
                owner = await self.session_owner()
                if owner and owner.get("held"):
                    detail = owner.get("owner_name") or "another client"
                    remote = owner.get("owner_remote")
                    if remote:
                        detail = f"{detail} ({remote})"
                    raise RuntimeError(f"iNex control is owned by {detail}; release it first")
                raise RuntimeError("iNex control is already owned")
            self.owned = True
            self.keepalive = asyncio.create_task(self.heartbeat())
            await self.open_worker(url, sdk_root, machine_id_file)

    async def open_worker(self, url, sdk_root, machine_id_file):
        root = Path(sdk_root)
        machine_id = Path(machine_id_file)
        if not (root / "env.sh").is_file() or not machine_id.is_file():
            raise RuntimeError("native iNex SDK and machine ID must be mounted")
        host = urlsplit(url).hostname
        host = f"[{host}]" if ":" in host else host
        env = dict(os.environ)
        env["HELIOS_MACHINE_ID_FILE"] = str(machine_id)
        parent, child = socket.socketpair()
        try:
            with child:
                self.native = await asyncio.create_subprocess_exec(
                    "/bin/bash",
                    "-c",
                    'source "$1/env.sh" >/dev/null && exec "$2" -u -m rokae.helios_waist.worker "$3" "$4"',
                    "waist-sdk",
                    str(root),
                    sys.executable,
                    host,
                    str(child.fileno()),
                    stdin=asyncio.subprocess.DEVNULL,
                    pass_fds=(child.fileno(),),
                    env=env,
                )
            self.native_reader, self.native_writer = await asyncio.open_connection(sock=parent)
        except BaseException:
            parent.close()
            raise
        if (await self._native_reply()).get("ready") is not True:
            raise RuntimeError("native iNex SDK worker not ready")

    async def _native_reply(self):
        try:
            line = await asyncio.wait_for(self.native_reader.readline(), 5)
        except (asyncio.TimeoutError, asyncio.CancelledError):
            if self.native.returncode is None:
                self.native.kill()
            raise
        if not line:
            raise RuntimeError("native iNex SDK worker exited before replying")
        message = json.loads(line)
        if "error" in message:
            raise RuntimeError(message["error"])
        return message

    async def _native_command(self, action, args=(), *, require_lease=True):
        if self.native is None:
            raise RuntimeError("native iNex worker is not open")
        # Attacker/other-HMI control changes arrive on the WebSocket and are
        # only noticed by receive(). Re-confirm the lease immediately before
        # any mutating native command so we never drive load/start/power after
        # control was lost. safe_stop's halt/cancel pass require_lease=False:
        # an emergency stop must work even if the lease is gone.
        if require_lease:
            await self.renew_lease()
        payload = json.dumps([action, args], allow_nan=False).encode() + b"\n"
        self.native_writer.write(payload)
        await asyncio.wait_for(self.native_writer.drain(), 1)
        return (await self._native_reply())["result"]

    async def close(self):
        failure = None
        try:
            if self.keepalive is not None:
                heartbeat, self.keepalive = self.keepalive, None
                heartbeat.cancel()
                # The heartbeat holds self.lock across two RPCs (heartbeat +
                # status). A cancel that lands mid-RPC needs longer than the
                # 1s transport budget to unwind; an over-eager timeout here
                # raises a bare TimeoutError that used to be mislabelled as a
                # lease-release failure.
                await asyncio.wait_for(
                    asyncio.gather(heartbeat, return_exceptions=True),
                    LEASE_RELEASE_TIMEOUT_S,
                )
            if self.owned and self.socket is not None:
                async def release_lease():
                    async with self.lock:
                        # The vendor iNex server can take several seconds to
                        # answer session/release while it tears down the native
                        # channel. Use a generous reply deadline here; the
                        # default 3s RPC deadline was the actual source of the
                        # on-robot "cleanup failed: TimeoutError" (it fired long
                        # before the outer wait_for below).
                        reply = await self.rpc(
                            "session/release", {}, lease=False,
                            reply_timeout=max(0.001, LEASE_RELEASE_TIMEOUT_S / 2),
                        )
                        if reply.get("ok") is False or reply.get("held") is True:
                            raise RuntimeError("iNex did not confirm lease release")

                # Bound lock acquisition as well as the RPC. A timed-out operation
                # must not prevent the independent transport cleanup below.
                await asyncio.wait_for(release_lease(), LEASE_RELEASE_TIMEOUT_S)
        except BaseException as exc:
            failure = exc
        finally:
            errors = await self._close_resources()
            self.owned = False
        if isinstance(failure, asyncio.CancelledError):
            raise failure
        if failure is not None or errors:
            detail = (str(failure) or type(failure).__name__) if failure is not None else ""
            # Surface the precise failure stage in the container log so an
            # on-robot cleanup fault can be diagnosed without guesswork.
            print(f"[waist] cleanup: failure={type(failure).__name__ if failure else 'none'}:{detail} "
                  f"resource_errors={errors}", flush=True)
            raise RuntimeError(
                "iNex session release/cleanup failed: " + "; ".join(
                    part for part in (detail, *errors) if part
                )
            ) from failure

    async def _close_resources(self):
        """Close every resource even if lease release or another close fails."""
        errors = []
        socket_closed = self.socket is None
        if self.socket is not None:
            try:
                await asyncio.wait_for(self.socket.close(), RESOURCE_CLOSE_TIMEOUT_S)
                socket_closed = True
            except (Exception, asyncio.CancelledError) as exc:
                errors.append(f"WebSocket close: {type(exc).__name__}")
        if self.client is not None:
            try:
                await asyncio.wait_for(self.client.close(), RESOURCE_CLOSE_TIMEOUT_S)
                self.client = None
                socket_closed = True  # ClientSession closes its transports too.
            except (Exception, asyncio.CancelledError) as exc:
                errors.append(f"HTTP client close: {type(exc).__name__}")
        if socket_closed:
            self.socket = None
        if self.native_writer is not None:
            try:
                self.native_writer.close()
            except Exception as exc:
                errors.append(f"worker channel close: {type(exc).__name__}")
        if self.native is not None:
            try:
                await asyncio.wait_for(self.native.wait(), RESOURCE_CLOSE_TIMEOUT_S)
            except (Exception, asyncio.CancelledError):
                try:
                    self.native.kill()
                except ProcessLookupError:
                    pass
                except Exception as exc:
                    errors.append(f"worker kill: {type(exc).__name__}")
                try:
                    await asyncio.wait_for(self.native.wait(), RESOURCE_CLOSE_TIMEOUT_S)
                except (Exception, asyncio.CancelledError) as exc:
                    errors.append(f"worker reap: {type(exc).__name__}")
                else:
                    self.native = None
            else:
                self.native = None
        if self.native is None:
            self.native_reader = self.native_writer = None
        return errors

    async def heartbeat(self):
        try:
            while True:
                await asyncio.sleep(0.4)
                async with self.lock:
                    await self.renew_lease()
        except Exception as exc:
            self.owned = False
            self.lease_error = str(exc) or type(exc).__name__

    async def renew_lease(self):
        heartbeat = await self.rpc("session/heartbeat", {}, lease=False)
        status = await self.rpc("session/status", {}, lease=False)
        if heartbeat.get("ok") is False or heartbeat.get("mine") is False or status.get("mine") is not True:
            self.owned = False
            raise RuntimeError("cannot verify iNex control lease")

    async def receive(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("waiting for iNex reply or feedback")
        msg = await self.socket.receive_json(timeout=remaining)
        if not isinstance(msg, dict):
            raise RuntimeError("invalid iNex message")
        method, data = msg.get("method"), msg.get("params")
        if method == "session/control" and isinstance(data, dict) and data.get("mine") is False and self.owned:
            self.owned = False
            raise RuntimeError("iNex control lease was lost")
        if method in TOPICS:
            if not isinstance(data, dict):
                raise RuntimeError(f"invalid iNex {method} feedback")
            self.messages[method] = (time.monotonic(), data)
            if method == JOINT:
                self.sequence += 1
        return msg

    def require_lease(self):
        if not self.owned:
            raise RuntimeError(self.lease_error or "iNex control lease is not held")

    async def rpc(self, method, params, *, lease=True, reply_timeout=3):
        if lease:
            self.require_lease()
        self.serial += 1
        request_id = self.serial
        await asyncio.wait_for(
            self.socket.send_json(
                {"jsonrpc": "2.0", "id": request_id, "method": method, "params": params}
            ),
            1,
        )
        deadline = time.monotonic() + reply_timeout
        while True:
            msg = await self.receive(deadline)
            if type(msg.get("id")) is not int or msg["id"] != request_id:
                continue
            reply = msg.get("result")
            if msg.get("error") is not None or not isinstance(reply, dict):
                raise RuntimeError(f"iNex rejected {method}: {msg.get('error')}")
            for field in ("status", "reject_reason", "error_code"):
                if field in reply and _integer(reply[field], field) != 0:
                    raise RuntimeError(f"iNex rejected {method}: {field}={reply[field]}")
            if not method.startswith("session/") and not ({"status", "error_code"} & reply.keys()):
                fields = ", ".join(sorted(reply)[:12]) or "none"
                raise RuntimeError(
                    f"iNex {method} did not acknowledge success (result fields: {fields})"
                )
            return reply

    async def session_owner(self):
        try:
            status = await self.rpc("session/status", {}, lease=False)
        except Exception:
            return None
        if not isinstance(status, dict):
            return None
        return {
            "held": bool(status.get("held")),
            "mine": bool(status.get("mine")),
            "owner_name": status.get("owner_name"),
            "owner_remote": status.get("owner_remote"),
        }

    async def sample(self):
        baseline = time.monotonic()
        deadline = baseline + 1.5
        while any(self.messages.get(topic, (0,))[0] < baseline for topic in TOPICS):
            await self.receive(deadline)
        system, plan, estop, joints = (self.messages[topic][1] for topic in TOPICS)
        stamp = min(self.messages[topic][0] for topic in TOPICS)
        angles = tuple(map(math.degrees, _axes(joints.get("pos", {}).get(FEEDBACK_GROUP), "waist position")))
        speeds = tuple(map(math.degrees, _axes(joints.get("vel", {}).get(FEEDBACK_GROUP), "waist velocity")))
        body = plan.get(PLAN_GROUP)
        if not isinstance(body, dict):
            raise RuntimeError("missing iNex body planner feedback")
        planner = _integer(body.get("planner_state"), "body planner state")
        global_active = _integer(plan.get("global_active"), "global activity")
        system_state = _integer(system.get("state"), "system state")
        robot_mode = _integer(system.get("robot_mode"), "robot mode")
        powered = bool(_integer(system.get("powered_mask"), "powered mask") & POWER_BIT)
        emergency = _integer(estop.get("estop_active"), "emergency stop")
        if emergency or system_state == 3 or planner == 4:
            state = "fault"
        elif planner in (1, 2) or global_active or system_state == 2:
            state = "running"
        elif not powered:
            state = "unpowered"
        elif system_state == 1:
            state = "ready"
        else:
            state = "idle"
        reasons = []
        if emergency:
            reasons.append(f"emergency stop is active ({emergency})")
        if not powered:
            reasons.append("body is not powered; run power_on first")
        if robot_mode not in ALLOWED_ROBOT_MODES:
            reasons.append(
                f"robot_mode={robot_mode} does not allow body motion; "
                "use WholeBody(3) or BodyOnly(4)"
            )
        if system_state != 1:
            reasons.append(f"iNex is not READY (state={system_state})")
        if planner not in (0, 3) or global_active:
            reasons.append(
                f"body planner is busy (planner_state={planner}, global_active={global_active})"
            )
        peak = max(map(abs, speeds), default=0.0)
        if peak > STATIONARY_DEG_S:
            reasons.append(f"body is not stationary ({peak:.3f} deg/s)")
        return WaistFeedback(
            self.sequence,
            stamp,
            stamp,
            angles,
            speeds,
            state,
            powered,
            robot_mode,
            emergency,
            system_state,
            planner,
            global_active,
            "; ".join(reasons) or None,
        )

    @staticmethod
    def require_ready(sample):
        if sample.not_ready:
            raise WaistNotReady(sample.not_ready)

    async def soft_limits(self, *, lease=True):
        result = await self.rpc("robot/get_soft_limits", {"part": PART}, lease=lease)
        if _integer(result.get("n"), "soft limit axis count") != BODY_AXES:
            raise RuntimeError("invalid iNex body soft-limit count")
        mins = _axes(result.get("q_min_deg"), "body minimum limits")
        maxs = _axes(result.get("q_max_deg"), "body maximum limits")
        return tuple(zip(mins, maxs))

    async def power(self, on, *, timeout=12):
        sample = await self.sample()
        # Power-on is the very act that moves the controller from state 0
        # (unpowered) to state 1 (READY), so it must not require READY already —
        # that would deadlock: the robot cannot be powered on from the driver.
        # Allow state 0 or 1, but never a fault (3) or an unknown state.
        state_ok = sample.system_state in ((0, 1) if on else (1,))
        if (sample.estop
                or not state_ok
                or sample.robot_mode not in ALLOWED_ROBOT_MODES
                or sample.planner_state not in (0, 3) or sample.global_active
                or max(map(abs, sample.speeds_deg_s)) > STATIONARY_DEG_S):
            raise WaistNotReady(
                "body power changes require a fault-free, idle, stationary controller; "
                "power_off additionally requires iNex READY (state=1)")
        await self._native_command("power", (1 if on else 0, POWER_GROUP))
        deadline = time.monotonic() + timeout
        while True:
            await self.renew_lease()
            sample = await self.sample()
            if sample.powered is bool(on):
                return sample
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"body power {'on' if on else 'off'} was not confirmed within {timeout}s"
                )
            await asyncio.sleep(0.1)

    async def move(self, target, speed_percent, cancel, *, timeout, start_timeout, tolerance):
        if cancel.is_set():
            raise WaistMotionCancelled("motion cancelled before start")
        sample = await self.sample()
        self.require_ready(sample)
        if cancel.is_set():
            raise WaistMotionCancelled("motion cancelled before start")
        await self.rpc("robot/set_motion_profile", {"part": PART, "profile": 1})
        if cancel.is_set():
            raise WaistMotionCancelled("motion cancelled before start")
        try:
            await self._native_command("load", (list(target), speed_percent / 100.0))
        except (Exception, asyncio.CancelledError):
            await self.safe_stop()
            raise
        if cancel.is_set():
            try:
                await self._native_command("cancel", require_lease=False)
                plan = await self._native_command("query", require_lease=False)
                if plan.get("waypoint_total") != 0 or plan.get("global_active"):
                    raise RuntimeError("waist queue clear was not confirmed")
            except Exception as exc:
                raise RuntimeError("motion cancelled but queue clear failed") from exc
            raise WaistMotionCancelled("motion cancelled before start")
        try:
            await self._native_command("start")
            if not cancel.is_set():
                await self.renew_lease()
        except (Exception, asyncio.CancelledError):
            await self.safe_stop()
            raise
        if cancel.is_set():
            await self.safe_stop()
            raise WaistMotionCancelled("motion cancelled after start")
        deadline = time.monotonic() + timeout
        start_deadline = time.monotonic() + start_timeout
        started = False
        last_lease = time.monotonic()
        try:
            while True:
                if time.monotonic() - last_lease >= 0.4:
                    await self.renew_lease()
                    last_lease = time.monotonic()
                if cancel.is_set():
                    raise WaistMotionCancelled("motion cancelled")
                sample = await self.sample()
                if sample.state == "fault":
                    raise RuntimeError(sample.not_ready or "iNex reported a fault")
                error = max(abs(a - t) for a, t in zip(sample.angles_deg, target))
                moving = (
                    sample.planner_state in (1, 2)
                    or sample.global_active
                    or max(map(abs, sample.speeds_deg_s)) > STATIONARY_DEG_S
                )
                if moving:
                    started = True
                if sample.planner_state in (0, 3) and not sample.global_active:
                    if max(map(abs, sample.speeds_deg_s)) <= STATIONARY_DEG_S:
                        if error <= tolerance:
                            return {
                                "state": "completed",
                                "angles_deg": list(sample.angles_deg),
                                "max_error_deg": round(error, 4),
                            }
                        if started:
                            raise RuntimeError(
                                f"waist path ended {error:.2f} deg from target "
                                f"(tolerance {tolerance:.2f} deg)"
                            )
                if not started and time.monotonic() >= start_deadline and error > tolerance:
                    raise RuntimeError("controller did not start the queued waist path")
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"waist move did not finish within {timeout}s")
                await asyncio.sleep(0.05)
        except (Exception, asyncio.CancelledError):
            await self.safe_stop()
            raise

    async def safe_stop(self):
        if self.native is None:
            return
        errors = []
        try:
            await self._native_command("halt", require_lease=False)
        except Exception as exc:
            errors.append(f"halt failed ({type(exc).__name__}: {exc})")
        deadline = time.monotonic() + SAFE_STOP_TIMEOUT_S
        standstill = False
        while time.monotonic() < deadline:
            try:
                sample = await self.sample()
            except Exception as exc:
                errors.append(f"feedback unavailable ({type(exc).__name__}: {exc})")
                break
            if sample.planner_state in (0, 3) and not sample.global_active:
                if max(map(abs, sample.speeds_deg_s)) <= STATIONARY_DEG_S:
                    standstill = True
                    break
            await asyncio.sleep(0.05)
        if not standstill:
            errors.append("waist did not reach standstill within the stop timeout")
        try:
            await self._native_command("cancel", require_lease=False)
        except Exception as exc:
            errors.append(f"cancel failed ({type(exc).__name__}: {exc})")
        plan = None
        try:
            plan = await self._native_command("query", require_lease=False)
        except Exception as exc:
            errors.append(f"queue query failed ({type(exc).__name__}: {exc})")
        if plan is not None and (plan.get("global_active") or plan.get("waypoint_total")):
            errors.append("queue still active after stop")
        if errors:
            raise RuntimeError("waist stop failed: " + "; ".join(errors))


class InexWaistController:
    def __init__(self, config):
        self.url = _validate_url(os.environ.get("HELIOS_STATE_URL", config["state_url"]))
        self.sdk_root = os.environ.get("HELIOS_INEX_SDK_ROOT", "/opt/helios-inex-sdk")
        self.machine_id_file = os.environ.get(
            "HELIOS_MACHINE_ID_FILE", "/opt/helios-inex-config/machine_id"
        )
        self.timeout = float(config.get("motion_timeout_s", 60))
        self.start_timeout = float(config.get("start_timeout_s", 4))
        self.tolerance = float(config.get("target_tolerance_deg", 1.0))
        self._session = None
        self._loop = None
        self._thread = None
        self.cleanup_error = None
        # True when all local resources were released cleanly but the vendor
        # iNex server did not answer session/release (bare TimeoutError). The
        # lease is dropped by the connection close; this is not a real leak.
        self.cleanup_benign = False

    def _start_loop(self):
        if self._loop is not None:
            raise RuntimeError("previous iNex session cleanup is still pending")
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(
            target=self._loop.run_forever, name="helios-waist", daemon=True
        )
        self._thread.start()

    def acquire(self):
        if self._session is not None:
            raise RuntimeError("iNex waist session is already open")
        self._start_loop()

        async def open_session():
            self._session = InexWaistSession()
            await self._session.open(
                self.url,
                acquire=True,
                sdk_root=self.sdk_root,
                machine_id_file=self.machine_id_file,
            )

        try:
            self._wait(open_session(), 20)
        except Exception:
            self.release()
            raise
        # A fresh session was acquired successfully, so any cleanup fault from
        # the previous session is now resolved. Clear it so status reports the
        # current, healthy state instead of a stale error.
        self.cleanup_error = None

    def _wait(self, coroutine, timeout):
        finished = threading.Event()

        async def invoke():
            try:
                return await coroutine
            finally:
                finished.set()

        future = asyncio.run_coroutine_threadsafe(invoke(), self._loop)
        try:
            return future.result(timeout=timeout)
        except concurrent.futures.TimeoutError:
            if finished.is_set():
                raise  # The coroutine itself raised TimeoutError.
            future.cancel()
            # Future.cancel() alone is not proof that the asyncio task ended.
            if not finished.wait(CANCEL_SETTLE_TIMEOUT_S):
                raise RuntimeError(
                    "iNex operation timed out; task cancellation is unconfirmed"
                ) from None
            raise TimeoutError(
                f"iNex operation timed out after {timeout:g}s; task cancelled"
            ) from None

    def _call(self, name, *args, wait_timeout=8, **kwargs):
        if self._session is None:
            raise RuntimeError("iNex waist session is not open")

        async def invoke():
            async with self._session.lock:
                return await getattr(self._session, name)(*args, **kwargs)

        return self._wait(invoke(), wait_timeout)

    def feedback(self):
        return self._call("sample", wait_timeout=4)

    def soft_limits(self):
        return self._call("soft_limits")

    def power(self, on):
        return self._call("power", on, wait_timeout=16)

    def move(self, target, speed_percent, cancel):
        return self._call(
            "move",
            tuple(target),
            int(speed_percent),
            cancel,
            wait_timeout=self.timeout + 20,
            timeout=self.timeout,
            start_timeout=self.start_timeout,
            tolerance=self.tolerance,
        )

    def release(self):
        if self._loop is None:
            return
        self.cleanup_benign = False
        failure = None
        try:
            if self._session is not None:
                # Must exceed the inner session/release budget (12s) plus the
                # transport-close budgets, so the outer wait never fires first
                # and reports a misleading timeout on a healthy cleanup.
                self._wait(self._session.close(), 20)
        except Exception as exc:
            failure = exc
        if self._session is not None and any(
            getattr(self._session, name, None) is not None
            for name in ("socket", "client", "native")
        ):
            self.cleanup_error = str(failure) if failure is not None else "iNex resources remain open"
            # Keep the loop/session reachable so cleanup can be retried. Never
            # discard a live socket/process and create a second control session.
            raise RuntimeError(self.cleanup_error)

        async def drain_tasks():
            pending = [task for task in asyncio.all_tasks()
                       if task is not asyncio.current_task() and not task.done()]
            for task in pending:
                task.cancel()
            if pending:
                _, remaining = await asyncio.wait(pending, timeout=2)
                if remaining:
                    raise RuntimeError("iNex tasks remain during shutdown")
                await asyncio.gather(*pending, return_exceptions=True)

        try:
            self._wait(drain_tasks(), 3)
        except Exception as exc:
            self.cleanup_error = str(exc)
            raise
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=3)
        if self._thread.is_alive():
            self.cleanup_error = "iNex event loop did not stop"
            raise RuntimeError(self.cleanup_error)
        self._loop.close()
        self._session = self._loop = self._thread = None
        self.cleanup_error = (str(failure) or type(failure).__name__) if failure is not None else None
        # Every local resource is closed and the loop stopped. If the only
        # complaint is a TimeoutError from the server not answering
        # session/release, the lease is released by the connection close and
        # this is a benign teardown, not a failed action. InexWaistSession.close()
        # re-raises the bare TimeoutError as RuntimeError("...cleanup failed")
        # `from` the original, so walk the cause chain instead of only checking
        # the top-level type (which is always RuntimeError on the robot).
        cause = failure
        while cause is not None and not isinstance(cause, TimeoutError):
            cause = cause.__cause__
        # concurrent.futures.Future drops the __cause__ chain across the thread
        # boundary, so the wrapped form also has to be recognised by its text.
        # InexWaistSession.close() always renders a bare release TimeoutError
        # as "...cleanup failed: TimeoutError".
        benign_timeout = (
            isinstance(failure, TimeoutError)
            or isinstance(cause, TimeoutError)
            or (
                failure is not None
                and "iNex session release/cleanup failed" in str(failure)
                and "TimeoutError" in str(failure)
            )
        )
        self.cleanup_benign = failure is not None and benign_timeout
        if failure is not None:
            raise RuntimeError(self.cleanup_error) from failure

    def status(self):
        reader = InexWaistController({"state_url": self.url})
        reader.sdk_root = self.sdk_root
        reader.machine_id_file = self.machine_id_file
        reader._start_loop()

        async def read():
            session = reader._session = InexWaistSession()
            await session.open(
                self.url,
                acquire=False,
                sdk_root=self.sdk_root,
                machine_id_file=self.machine_id_file,
            )
            sample = await session.sample()
            owner = await session.session_owner()
            limits = None
            try:
                limits = await session.soft_limits(lease=False)
            except Exception:
                limits = None
            return sample, owner, limits

        warnings = []
        try:
            sample, owner, limits = reader._wait(read(), 10)
        finally:
            try:
                reader.release()
            except RuntimeError:
                # The probe never owns a lease. Only tolerate a timeout after
                # release has verified that the reader is fully closed.
                if not reader.cleanup_benign:
                    raise
                warnings.append(f"status cleanup: {reader.cleanup_error}")
        return {
            **({"warnings": warnings} if warnings else {}),
            "state": sample.state,
            "powered": sample.powered,
            "robot_mode": sample.robot_mode,
            "system_state": sample.system_state,
            "planner_state": sample.planner_state,
            "global_active": sample.global_active,
            "estop": sample.estop,
            "angles_deg": [round(v, 4) for v in sample.angles_deg],
            "speeds_deg_s": [round(v, 4) for v in sample.speeds_deg_s],
            "not_ready": sample.not_ready,
            "limits_deg": [[round(lo, 3), round(hi, 3)] for lo, hi in limits] if limits else None,
            "session": owner,
            "cleanup_error": self.cleanup_error,
        }
