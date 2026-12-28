"""Start and watch X-humanoid Omni's host systemd services from the container.

Omni's robot stack runs on the host as three pre-installed units
(`body_control`, `livox_mid360s`, `rl_control`). With the host system D-Bus
socket mounted (`deploy/service.yml`) the driver talks to systemd directly, so
nobody has to SSH in and run `bash omni_run.sh`.

`HostServiceSupervisor` does two things:

* **Bootstrap** (`ensure_host_services`): at container start, start any unit
  that is not running, in order, waiting for its telemetry before the next one.
  A unit whose telemetry already arrives (e.g. a manual `omni_run.sh` in tmux)
  is left alone.
* **Watch** (`check_once`, every `check_interval_s`): report each unit's health
  (`ok` / `no_telemetry` / `stopped` / `failed` / `unknown`) to the hub, where
  `loco` surfaces it, and start a unit again when systemd reports it `failed`
  (crashed). `rl_control` is only started once `body_control` is healthy.

What it never does: `StopUnit` or `RestartUnit`, so neither a container restart
nor `stop-project` can drop a standing robot; restart a unit that is still
`active` but has gone quiet (that needs a human, the robot may be standing);
or start a unit that is `inactive` after bootstrap — a clean stop means somebody
stopped it on purpose. `rl_control` always boots into PASSIVE (zero torque).

FastDDS shared memory: `body_control` runs as root and creates its
`/dev/shm/fastrtps_*` files 0644, which `rl_control` (User=nvidia) cannot open,
so `/body/cmd_ctrl` never reaches the legs. With `shm_group_gid` set, every
check re-grants group-rw on those files; it is idempotent, so it only touches
files created since the last check (e.g. after systemd restarted
`body_control` on its own).

`OMNI_AUTO_START_HOST_SERVICES=0` (or `host_services.auto_start: false`) turns
all of it off.
"""
from __future__ import annotations

import glob
import grp
import os
import re
import shutil
import stat
import subprocess
import threading
import time
from typing import Any, Callable


DEFAULT_DBUS_SOCKET = "/run/dbus/system_bus_socket"
_SYSTEMD_DEST = "org.freedesktop.systemd1"
_SYSTEMD_PATH = "/org/freedesktop/systemd1"
_SYSTEMD_MGR = "org.freedesktop.systemd1.Manager"
_SYSTEMD_UNIT_IFACE = "org.freedesktop.systemd1.Unit"
_DBUS_PROPS_IFACE = "org.freedesktop.DBus.Properties"

# Code-level allowlist: config.yaml may NEVER instruct D-Bus to start arbitrary
# host systemd units — only Omni's three pre-installed read-only vendor units.
ALLOWED_HOST_UNITS: frozenset[str] = frozenset({
    "body_control.service",
    "livox_mid360s.service",
    "rl_control.service",
})


def _env_enabled(cfg: dict) -> bool:
    raw_env = os.environ.get("OMNI_AUTO_START_HOST_SERVICES")
    if raw_env is not None and raw_env.strip() != "":
        return raw_env.strip().lower() not in ("0", "false", "no", "off")
    return bool(cfg.get("auto_start", True))


def _default_run(cmd: list[str], timeout: float = 5.0) -> tuple[int, str, str]:
    proc = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )
    return proc.returncode, proc.stdout, proc.stderr


class _SystemdDBusClient:
    """Minimal host systemd client using `busctl` or `dbus-send` over system D-Bus."""

    def __init__(
        self,
        socket_path: str = DEFAULT_DBUS_SOCKET,
        *,
        runner: Callable[[list[str], float], tuple[int, str, str]] | None = None,
        which: Callable[[str], str | None] = shutil.which,
    ):
        self._socket_path = socket_path
        self._addr = f"unix:path={socket_path}"
        self._run = runner or _default_run
        self._busctl = which("busctl")
        self._dbus_send = which("dbus-send")

    @property
    def backend(self) -> str | None:
        if self._busctl:
            return "busctl"
        if self._dbus_send:
            return "dbus-send"
        return None

    def get_unit_active_state(self, unit: str) -> str | None:
        """Return systemd ActiveState ('active', 'inactive', 'activating', ...) or None."""
        if self._busctl:
            rc, out, _ = self._run(
                [
                    self._busctl, f"--address={self._addr}",
                    "call", _SYSTEMD_DEST, _SYSTEMD_PATH, _SYSTEMD_MGR,
                    "LoadUnit", "s", unit,
                ],
                5.0,
            )
            if rc != 0:
                return None
            m = re.search(r'"([^"]+)"', out)
            if not m:
                return None
            unit_path = m.group(1)
            rc2, out2, _ = self._run(
                [
                    self._busctl, f"--address={self._addr}",
                    "get-property", _SYSTEMD_DEST, unit_path,
                    _SYSTEMD_UNIT_IFACE, "ActiveState",
                ],
                5.0,
            )
            if rc2 != 0:
                return None
            m2 = re.search(r'"([^"]+)"', out2)
            return m2.group(1) if m2 else None

        if self._dbus_send:
            # IMPORTANT: `dbus-send` requires `--bus=` (not `--address=`) to connect
            # to a message bus and send `org.freedesktop.DBus.Hello`. Using `--address=`
            # enters peer-to-peer mode and hangs until `DBus.Error.NoReply`.
            rc, out, _ = self._run(
                [
                    self._dbus_send, f"--bus={self._addr}", "--print-reply=literal",
                    f"--dest={_SYSTEMD_DEST}", _SYSTEMD_PATH,
                    f"{_SYSTEMD_MGR}.LoadUnit", f"string:{unit}",
                ],
                5.0,
            )
            if rc != 0:
                return None
            m = re.search(r"(/org/freedesktop/systemd1/unit/\S+)", out)
            if not m:
                return None
            unit_path = m.group(1)
            rc2, out2, _ = self._run(
                [
                    self._dbus_send, f"--bus={self._addr}", "--print-reply=literal",
                    f"--dest={_SYSTEMD_DEST}", unit_path,
                    f"{_DBUS_PROPS_IFACE}.Get",
                    f"string:{_SYSTEMD_UNIT_IFACE}", "string:ActiveState",
                ],
                5.0,
            )
            if rc2 != 0:
                return None
            tokens = out2.strip().split()
            return tokens[-1].strip('"') if tokens else None

        return None

    def reset_failed(self, unit: str) -> None:
        """ResetFailedUnit: clear systemd's start rate limit so StartUnit is accepted."""
        if self._busctl:
            self._run([self._busctl, f"--address={self._addr}", "call", _SYSTEMD_DEST,
                       _SYSTEMD_PATH, _SYSTEMD_MGR, "ResetFailedUnit", "s", unit], 5.0)
        elif self._dbus_send:
            self._run([self._dbus_send, f"--bus={self._addr}", "--print-reply",
                       f"--dest={_SYSTEMD_DEST}", _SYSTEMD_PATH,
                       f"{_SYSTEMD_MGR}.ResetFailedUnit", f"string:{unit}"], 5.0)

    def start_unit(self, unit: str) -> tuple[bool, str]:
        """Call systemd StartUnit(unit, 'replace'). Strictly idempotent."""
        if self._busctl:
            rc, out, err = self._run(
                [
                    self._busctl, f"--address={self._addr}",
                    "call", _SYSTEMD_DEST, _SYSTEMD_PATH, _SYSTEMD_MGR,
                    "StartUnit", "ss", unit, "replace",
                ],
                8.0,
            )
            return (rc == 0), (out.strip() if rc == 0 else (err.strip() or out.strip()))

        if self._dbus_send:
            rc, out, err = self._run(
                [
                    self._dbus_send, f"--bus={self._addr}", "--print-reply",
                    f"--dest={_SYSTEMD_DEST}", _SYSTEMD_PATH,
                    f"{_SYSTEMD_MGR}.StartUnit", f"string:{unit}", "string:replace",
                ],
                10.0,
            )
            return (rc == 0), (out.strip() if rc == 0 else (err.strip() or out.strip()))

        return False, "neither busctl nor dbus-send is available in container"


def _telemetry_already_live(hub: Any, key: str | None) -> bool:
    if hub is None or not key:
        return False
    try:
        stats = hub.stats()
    except Exception:
        return False
    if key == "body":
        return int(stats.get("body_received") or 0) > 0
    if key == "motion":
        return int(stats.get("motion_received") or 0) > 0
    return False


def _resolve_shm_group_gid(configured_gid: int | str | None) -> int | None:
    """Return explicit positive GID for 0660 SHM grant, or None to skip SHM chmod.

    Accepts either:
      - a positive integer (or numeric string), required inside containers where the
        host's `/etc/group` is not mounted (e.g. `1000` for Jetson Thor's `nvidia` group), or
      - a group name string resolved via `grp.getgrnam`, failing closed to `None` if absent.
    """
    if configured_gid is None or isinstance(configured_gid, bool):
        return None
    if isinstance(configured_gid, str):
        raw = configured_gid.strip()
        if not raw:
            return None
        try:
            gid = int(raw)
        except ValueError:
            try:
                gid = grp.getgrnam(raw).gr_gid
            except KeyError:
                return None
            return gid if gid > 0 else None
        return gid if gid > 0 else None
    try:
        gid = int(configured_gid)
    except (TypeError, ValueError):
        return None
    return gid if gid > 0 else None


def _grant_fastdds_shm_group(
    shm_dir: str = "/dev/shm",
    *,
    target_gid: int | None = None,
    owner_uid: int = 0,
    chown_fn: Callable[[str, int, int], None] = os.chown,
) -> int:
    """Grant group-scoped (0660, NEVER world-writable 0666) access on root-owned Omni SHM files.

    Helper contract: does nothing (returns 0) unless an explicit positive `target_gid`
    is supplied (no hardcoded GID fallback inside Python). Note that Omni's shipped
    `config.yaml` sets `host_services.shm_group_gid: 1000` (Jetson Thor L4T `nvidia`
    GID) by default so zero-SSH Omni deployments work out of the box; comment out or
    omit `shm_group_gid` in `config.yaml` to disable host `/dev/shm` chmod completely.

    Why this is needed and why it does NOT affect Agent Core / Perception:
      * Fleet containers load `/opt/phanthy-motus/dds-local.xml` (`useBuiltinTransports=false`,
        UDPv4 127.0.0.1 only) and do NOT create FastDDS SHM segments.
      * Host vendor `body_control.service` (`User=root`) creates `0644 root:root` files under
        `/dev/shm/fastrtps_*` and `/dev/shm/sem.fastrtps_*`, while `rl_control.service` runs
        as `User=nvidia` (`gid=1000`) and gets EACCES opening `sem.fastrtps_port7004_mutex`
        for `/body/cmd_ctrl` unless group-rw is granted to `nvidia`.
      * Applying `chown(owner, target_gid)` + `chmod(0o660)` grants `rw` strictly to `root`
        and the vendor `nvidia` group while keeping `other` bits at `0` (never world-writable).
      * Single-occupant host assumption: because the driver container does NOT use `pid: host`,
        it cannot map host `/dev/shm` files back to vendor PIDs via `/proc/<pid>/maps`. This
        helper therefore assumes Omni's host `body_control.service` is the sole root-owned
        FastDDS SHM participant on this Jetson robot (all Phanthy Motus fleet containers run
        on `dds-local.xml` UDP-only and create zero FastDDS SHM files). On multi-robot or
        shared hosts running unrelated root FastDDS SHM participants, omit `shm_group_gid`
        (or set `OMNI_AUTO_START_HOST_SERVICES=0`) and manage host permissions outside the container.
    """
    gid = _resolve_shm_group_gid(target_gid)
    if gid is None:
        return 0
    touched: list[str] = []
    failed_samples: list[str] = []
    open_flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    for pattern in ("fastrtps_*", "sem.fastrtps_*"):
        for path in sorted(glob.glob(os.path.join(shm_dir, pattern))):
            fd = -1
            try:
                # Open with O_NOFOLLOW and operate strictly on the opened fd (fstat/fchown/fchmod)
                # so symlinks or TOCTOU swaps in host /dev/shm can never be followed.
                fd = os.open(path, open_flags)
                st = os.fstat(fd)
                if not stat.S_ISREG(st.st_mode) or st.st_uid != owner_uid:
                    continue
                needs_gid = st.st_gid != gid
                needs_mode = (st.st_mode & 0o777) != 0o660
                if not needs_gid and not needs_mode:
                    continue
                if needs_gid:
                    if chown_fn is os.chown and hasattr(os, "fchown"):
                        os.fchown(fd, -1, gid)
                    else:
                        chown_fn(path, -1, gid)
                if needs_mode:
                    if hasattr(os, "fchmod"):
                        os.fchmod(fd, 0o660)
                    else:
                        os.chmod(path, 0o660)
                touched.append(os.path.basename(path))
            except OSError as exc:
                if len(failed_samples) < 3:
                    failed_samples.append(f"{os.path.basename(path)}({exc.strerror or exc})")
            finally:
                if fd >= 0:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
    if failed_samples:
        print(
            f"[host_services] skipped/failed SHM group grant in {shm_dir}: {', '.join(failed_samples)}",
            flush=True,
        )
    if touched:
        preview = ", ".join(touched[:12])
        if len(touched) > 12:
            preview += f", ... (+{len(touched) - 12} more)"
        print(
            f"[host_services] set group-rw (0660, gid={gid}) on {len(touched)} "
            f"root-owned FastDDS SHM/sem file(s) in {shm_dir}: {preview}",
            flush=True,
        )
    return len(touched)


def ensure_host_services(
    host_cfg: dict | None,
    *,
    hub: Any = None,
    socket_path: str = DEFAULT_DBUS_SOCKET,
    shm_dir: str = "/dev/shm",
    shm_group_gid: int | None = None,
    shm_owner_uid: int = 0,
    chown_fn: Callable[[str, int, int], None] = os.chown,
    runner: Callable[[list[str], float], tuple[int, str, str]] | None = None,
    which: Callable[[str], str | None] = shutil.which,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Ensure allowlisted Omni host systemd units are running (idempotent)."""
    def _record(result: dict[str, Any]) -> dict[str, Any]:
        if hub is not None and hasattr(hub, "set_host_services_result"):
            try:
                hub.set_host_services_result(result)
            except Exception:
                pass
        return result

    cfg = dict(host_cfg or {})
    if not _env_enabled(cfg):
        return _record({"enabled": False, "results": {}})

    wait_s = max(0.0, float(cfg.get("startup_wait_s", 1.5)))
    if wait_s > 0.0:
        sleep_fn(wait_s)

    if not os.path.exists(socket_path):
        print(
            f"[host_services] D-Bus socket {socket_path} not mounted; skipping host auto-start",
            flush=True,
        )
        return _record({"enabled": True, "skipped": "dbus_socket_missing", "results": {}})

    client = _SystemdDBusClient(socket_path, runner=runner, which=which)
    if client.backend is None:
        print("[host_services] neither busctl nor dbus-send found; skipping host auto-start", flush=True)
        return _record({"enabled": True, "skipped": "dbus_cli_missing", "results": {}})

    raw_units = cfg.get("units")
    units = list(raw_units) if isinstance(raw_units, list) else []
    if not units:
        return _record({"enabled": True, "skipped": "no_units_configured", "results": {}})

    cfg_gid = cfg.get("shm_group_gid")
    effective_gid = _resolve_shm_group_gid(shm_group_gid if shm_group_gid is not None else cfg_gid)

    def _grant_shm() -> int:
        return _grant_fastdds_shm_group(
            shm_dir, target_gid=effective_gid, owner_uid=shm_owner_uid, chown_fn=chown_fn,
        )

    results: dict[str, Any] = {}
    total_adjusted = 0
    for entry in units:
        if isinstance(entry, str):
            unit = entry
            telemetry_key = None
            after_delay = 0.0
            wait_telemetry_s = 0.0
        else:
            unit = str(entry.get("unit", "")).strip()
            telemetry_key = entry.get("telemetry_key")
            after_delay = max(0.0, float(entry.get("after_start_delay_s", 0.0)))
            wait_telemetry_s = max(0.0, float(entry.get("wait_for_telemetry_s", 0.0)))
        if not unit:
            continue

        # Hard allowlist check — never start arbitrary units from config.yaml
        if unit not in ALLOWED_HOST_UNITS:
            results[unit] = {"action": "rejected", "reason": "unit_not_allowlisted"}
            print(f"[host_services] {unit}: rejected (not in ALLOWED_HOST_UNITS)", flush=True)
            continue

        # 1) Never conflict with a manually launched omni_run.sh session
        if _telemetry_already_live(hub, telemetry_key):
            if unit == "body_control.service":
                total_adjusted += _grant_shm()
            results[unit] = {"action": "skipped", "reason": "telemetry_already_live"}
            print(f"[host_services] {unit}: skipped (live telemetry already arriving)", flush=True)
            continue

        # 2) Check systemd ActiveState first
        try:
            active_state = client.get_unit_active_state(unit)
        except Exception as exc:
            active_state = None
            print(f"[host_services] {unit}: state probe error ({exc})", flush=True)

        if active_state in ("active", "activating"):
            if unit == "body_control.service":
                total_adjusted += _grant_shm()
            results[unit] = {"action": "skipped", "reason": f"already_{active_state}"}
            print(f"[host_services] {unit}: already {active_state}", flush=True)
            continue

        # 3) Strictly idempotent StartUnit — grant group-rw once before starting rl_control
        if unit == "rl_control.service":
            total_adjusted += _grant_shm()
        try:
            ok, detail = client.start_unit(unit)
        except Exception as exc:
            ok, detail = False, str(exc)

        results[unit] = {
            "action": "started" if ok else "failed",
            "previous_state": active_state,
            "detail": detail[:200],
        }
        status_word = "started" if ok else f"failed ({detail[:120]})"
        print(f"[host_services] {unit}: {status_word}", flush=True)
        if ok and wait_telemetry_s > 0.0 and hub is not None and telemetry_key:
            waited = 0.0
            poll_step = 0.25
            while waited < wait_telemetry_s and not _telemetry_already_live(hub, telemetry_key):
                step = min(poll_step, wait_telemetry_s - waited)
                sleep_fn(step)
                waited += step
        if ok and after_delay > 0.0:
            sleep_fn(after_delay)
        if ok and unit == "body_control.service":
            total_adjusted += _grant_shm()

    # Final pass only when at least one unit was started in this bootstrap run
    if any(r.get("action") == "started" for r in results.values()):
        total_adjusted += _grant_shm()
    out: dict[str, Any] = {"enabled": True, "backend": client.backend, "results": results}
    body_res = results.get("body_control.service") or {}
    rl_res = results.get("rl_control.service") or {}
    preexisting = [
        name for name, r in (("body_control.service", body_res), ("rl_control.service", rl_res))
        if r.get("action") == "skipped"
    ]
    if total_adjusted > 0 and preexisting:
        warn = (
            f"adjusted {total_adjusted} stale root-owned FastDDS SHM/sem file(s) to 0660 while "
            f"{', '.join(preexisting)} already running; if joints do not actuate in FIXEDPOSE, "
            "first ensure the robot is supported or safely returned to PASSIVE, then reboot the robot "
            "or run 'sudo systemctl stop rl_control.service && sudo systemctl restart body_control.service' "
            "and restart the driver container."
        )
        print(f"[host_services] WARNING: {warn}", flush=True)
        out["shm_warning"] = warn
    unit_summary = ", ".join(
        f"{u}={r.get('action')}({r.get('reason') or r.get('previous_state') or 'ok'})"
        for u, r in results.items()
    )
    print(
        f"[host_services] summary: backend={client.backend} shm_gid={effective_gid} "
        f"shm_adjusted={total_adjusted} warning={'yes' if 'shm_warning' in out else 'no'} "
        f"units=[{unit_summary}]",
        flush=True,
    )
    return _record(out)


def _unit_entries(cfg: dict) -> list[dict]:
    out = []
    for entry in cfg.get("units") or []:
        entry = {"unit": entry} if isinstance(entry, str) else dict(entry)
        if str(entry.get("unit", "")).strip() in ALLOWED_HOST_UNITS:
            out.append(entry)
    return out


def _telemetry_age(hub: Any, key: str | None) -> float | None:
    if hub is None or key not in ("body", "motion"):
        return None
    try:
        return hub.stats().get(f"{key}_age_s")
    except Exception:
        return None


class HostServiceSupervisor:
    """Bundle member with no card: bootstraps the host units, then watches them."""

    RESTART_DEPENDS_ON = {"rl_control.service": "body_control.service"}

    def __init__(
        self,
        host_cfg: dict | None,
        hub: Any,
        *,
        socket_path: str = DEFAULT_DBUS_SOCKET,
        shm_dir: str = "/dev/shm",
        runner: Callable[[list[str], float], tuple[int, str, str]] | None = None,
        which: Callable[[str], str | None] = shutil.which,
        clock: Callable[[], float] = time.monotonic,
        chown_fn: Callable[[str, int, int], None] = os.chown,
    ):
        self._cfg = dict(host_cfg or {})
        self._hub = hub
        self._socket_path = socket_path
        self._shm_dir = shm_dir
        self._runner = runner
        self._which = which
        self._clock = clock
        self._chown_fn = chown_fn
        self._client: _SystemdDBusClient | None = None
        self._units = _unit_entries(self._cfg)
        self._interval = max(1.0, float(self._cfg.get("check_interval_s", 5.0)))
        self._fresh_s = max(0.1, float(self._cfg.get("telemetry_fresh_s", 2.0)))
        self._backoff_max = max(self._interval, float(self._cfg.get("restart_backoff_max_s", 120.0)))
        self._gid = _resolve_shm_group_gid(self._cfg.get("shm_group_gid"))
        self._restart: dict[str, dict[str, Any]] = {}
        self._bootstrap: dict[str, Any] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def get_tools(self) -> list[dict]:
        return []

    def start(self) -> None:
        if not _env_enabled(self._cfg):
            self._record({"enabled": False})
            return
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="omni_host_services")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _record(self, result: dict) -> dict:
        if self._hub is not None and hasattr(self._hub, "set_host_services_result"):
            self._hub.set_host_services_result(result)
        return result

    def _loop(self) -> None:
        try:
            self._bootstrap = ensure_host_services(
                self._cfg, hub=self._hub, socket_path=self._socket_path, shm_dir=self._shm_dir,
                chown_fn=self._chown_fn, runner=self._runner, which=self._which,
            )
        except Exception as exc:
            print(f"[host_services] bootstrap error: {exc}", flush=True)
        if self._bootstrap.get("skipped"):
            return  # no D-Bus socket / CLI / units: nothing to watch, already reported
        while not self._stop.wait(self._interval):
            try:
                self.check_once()
            except Exception as exc:
                print(f"[host_services] check error: {exc}", flush=True)

    def _unit_health(self, unit: str, key: str | None, state: str | None) -> str:
        age = _telemetry_age(self._hub, key)
        if age is not None and age <= self._fresh_s:
            return "ok"
        if state in ("active", "activating"):
            return "no_telemetry" if key else "ok"
        if state == "failed":
            return "failed"
        if state in ("inactive", "deactivating"):
            return "stopped"
        return "unknown"

    def check_once(self) -> dict:
        if self._client is None:
            self._client = _SystemdDBusClient(self._socket_path, runner=self._runner, which=self._which)
        client = self._client
        now = self._clock()
        units: dict[str, dict[str, Any]] = {}
        for entry in self._units:
            unit = str(entry["unit"]).strip()
            key = entry.get("telemetry_key")
            try:
                state = client.get_unit_active_state(unit)
            except Exception:
                state = None
            health = self._unit_health(unit, key, state)
            rs = self._restart.setdefault(unit, {"restarts": 0, "backoff": self._interval, "next": 0.0})
            info: dict[str, Any] = {"state": state, "health": health, "restarts": rs["restarts"]}
            if health == "ok":
                rs["backoff"] = self._interval
            elif health == "failed" and entry.get("restart_on_failure", True):
                dep = self.RESTART_DEPENDS_ON.get(unit)
                if dep and units.get(dep, {}).get("health") != "ok":
                    info["waiting_for"] = dep
                elif now >= rs["next"]:
                    client.reset_failed(unit)
                    if unit == "rl_control.service":
                        self._grant_shm()
                    ok, detail = client.start_unit(unit)
                    rs["restarts"] += 1
                    info["restarts"] = rs["restarts"]
                    info["health"] = "restarting" if ok else "failed"
                    if not ok:
                        info["last_error"] = detail[:200]
                    rs["next"] = now + rs["backoff"]
                    rs["backoff"] = min(rs["backoff"] * 2, self._backoff_max)
                    print(f"[host_services] {unit} was failed; start {'ok' if ok else 'failed: ' + detail[:120]} "
                          f"(attempt {rs['restarts']}, next retry >= {rs['backoff']:.0f}s)", flush=True)
            if rs.get("last_health") != info["health"]:
                if rs.get("last_health") is not None:
                    print(f"[host_services] {unit}: {rs['last_health']} -> {info['health']} (systemd {state})", flush=True)
                rs["last_health"] = info["health"]
            units[unit] = info
        self._grant_shm()
        result = {
            "enabled": True,
            "healthy": all(u["health"] == "ok" for u in units.values()),
            "units": units,
        }
        if self._bootstrap.get("shm_warning"):
            result["shm_warning"] = self._bootstrap["shm_warning"]
        return self._record(result)

    def _grant_shm(self) -> int:
        return _grant_fastdds_shm_group(self._shm_dir, target_gid=self._gid, chown_fn=self._chown_fn)
