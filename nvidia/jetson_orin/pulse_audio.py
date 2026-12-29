"""Host PulseAudio discovery, USB/Bluetooth endpoint enumeration, and shared BT card arbitration.

Runs ``pactl`` / ``parec`` / ``paplay`` against the Jetson Orin host's PulseAudio
server (typically ``/run/user/1000/pulse/native``) so both USB audio devices and
Bluetooth audio peripherals work concurrently without locking ``/dev/snd``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import glob
import logging
import os
import re
import subprocess
import threading
import time
from typing import Any, Callable

from nvidia.jetson_orin.bluetooth_audio import (
    BluetoothAudioDevice,
    BluetoothAudioManager,
    BluetoothReadiness,
    mac_to_pulse_suffix,
    normalize_mac,
)

log = logging.getLogger(__name__)

_PACTL_TIMEOUT_S = 2.0

# Preferred profile ordering for Bluetooth duplex (mic + speaker) vs speaker-only playback.
_DUPLEX_PROFILE_PRIORITY = (
    "headset-head-unit-msbc",
    "headset_head_unit",
    "handsfree_head_unit",
    "headset-head-unit",
    "headset-head-unit-cvsd",
)
_SPEAKER_ONLY_PROFILE_PRIORITY = (
    "a2dp-sink-aac",
    "a2dp-sink-sbc_xq",
    "a2dp-sink-sbc",
    "a2dp-sink",
    "a2dp_sink",
)

_BT_MAC_IN_NAME_RE = re.compile(r"([0-9A-Fa-f]{2}(?:_[0-9A-Fa-f]{2}){5})")


@dataclass(frozen=True)
class PulseEndpoint:
    kind: str  # "source" | "sink"
    pulse_name: str
    pulse_id: int
    display_name: str
    transport: str  # "usb" | "bluetooth" | "internal"
    muted: bool | None = None
    bluetooth_mac: str = ""

    @property
    def device_id(self) -> str:
        if self.transport == "bluetooth" and self.bluetooth_mac:
            return f"bt:{self.bluetooth_mac}"
        return f"{self.transport}:{self.pulse_name}"

    def display_title(self) -> str:
        prefix = {"usb": "USB", "bluetooth": "蓝牙·已连接", "internal": "板载"}.get(self.transport, self.transport)
        ident = self.bluetooth_mac if self.bluetooth_mac else self.pulse_name
        return f"[{prefix}] {self.display_name} ({ident})"

    def to_dict(self) -> dict[str, Any]:
        return {
            "device_id": self.device_id,
            "transport": self.transport,
            "kind": self.kind,
            "pulse_name": self.pulse_name,
            "pulse_id": self.pulse_id,
            "name": self.display_name,
            "muted": self.muted,
            "bluetooth_mac": self.bluetooth_mac,
        }


@dataclass(frozen=True)
class PulseProfile:
    name: str
    description: str
    sinks: int
    sources: int
    available: bool


@dataclass(frozen=True)
class PulseCard:
    card_id: int
    name: str
    active_profile: str
    profiles: dict[str, PulseProfile] = field(default_factory=dict)
    bluetooth_mac: str = ""


def _extract_bt_mac(name: str, props: dict[str, str]) -> str:
    for candidate in (props.get("device.string", ""), props.get("api.bluez5.address", "")):
        if candidate:
            try:
                return normalize_mac(candidate)
            except ValueError:
                pass
    match = _BT_MAC_IN_NAME_RE.search(name)
    if match:
        try:
            return normalize_mac(match.group(1))
        except ValueError:
            pass
    return ""


def _is_realsense_dummy_audio(name: str, label: str, props: dict[str, str]) -> bool:
    hay = " ".join((name, label, props.get("device.product.name", ""), props.get("device.vendor.name", ""))).lower()
    return "realsense" in hay


def parse_pulse_endpoints(text: str, kind: str, *, include_internal: bool = False) -> list[PulseEndpoint]:
    """Parse ``LC_ALL=C pactl list sources`` or ``pactl list sinks`` output."""
    if kind not in ("source", "sink"):
        raise ValueError(f"Unsupported PulseAudio endpoint kind: {kind!r}")
    header = "Source #" if kind == "source" else "Sink #"
    results: list[PulseEndpoint] = []

    for block in re.split(rf"(?m)^{header}", text)[1:]:
        number_str, _, body = block.partition("\n")
        if not number_str.strip().isdigit():
            continue
        pulse_id = int(number_str.strip())
        fields = dict(re.findall(r"(?m)^[ \t]*(Name|Description|Mute):[ \t]+(.+)$", body))
        props = dict(re.findall(r'(?m)^\s*([\w.\-]+)\s+=\s+"([^"]*)"', body))
        name = fields.get("Name", "").strip()
        if not name:
            continue
        if kind == "source" and name.endswith(".monitor"):
            continue
        if props.get("device.class", "sound") not in ("sound", ""):
            continue

        bus = props.get("device.bus", "").strip().lower()
        api = props.get("device.api", "").strip().lower()
        lower_name = name.lower()
        if (
            bus == "bluetooth"
            or api == "bluez5"
            or lower_name.startswith(("bluez_source.", "bluez_sink.", "bluez_input.", "bluez_output."))
        ):
            transport = "bluetooth"
        elif bus == "usb" or lower_name.startswith(("alsa_input.usb-", "alsa_output.usb-")):
            transport = "usb"
        else:
            transport = "internal"

        if transport == "internal" and not include_internal:
            continue

        label = (
            props.get("device.description")
            or props.get("device.product.name")
            or fields.get("Description")
            or name
        ).strip()
        if transport == "usb" and _is_realsense_dummy_audio(name, label, props):
            continue

        bt_mac = _extract_bt_mac(name, props) if transport == "bluetooth" else ""
        muted = {"yes": True, "no": False}.get(fields.get("Mute", "").strip().lower())
        results.append(
            PulseEndpoint(
                kind=kind,
                pulse_name=name,
                pulse_id=pulse_id,
                display_name=label,
                transport=transport,
                muted=muted,
                bluetooth_mac=bt_mac,
            )
        )
    return results


def parse_pulse_cards(text: str) -> list[PulseCard]:
    """Parse ``LC_ALL=C pactl list cards`` output."""
    cards: list[PulseCard] = []
    for block in re.split(r"(?m)^Card #", text)[1:]:
        number_str, _, body = block.partition("\n")
        if not number_str.strip().isdigit():
            continue
        card_id = int(number_str.strip())
        name_m = re.search(r"(?m)^[ \t]*Name:[ \t]+(.+)$", body)
        if not name_m:
            continue
        card_name = name_m.group(1).strip()
        active_m = re.search(r"(?m)^[ \t]*Active Profile:[ \t]+(.+)$", body)
        active_profile = active_m.group(1).strip() if active_m else ""
        props = dict(re.findall(r'(?m)^\s*([\w.\-]+)\s+=\s+"([^"]*)"', body))

        profiles: dict[str, PulseProfile] = {}
        prof_section = re.search(r"(?ms)^[ \t]*Profiles:\n(.*?)(?=^[ \t]*Active Profile:|\Z)", body)
        if prof_section:
            for line in prof_section.group(1).splitlines():
                m = re.match(
                    r"^\s*([^\s:]+):\s*(.*?)\s*\(sinks:\s*(\d+),\s*sources:\s*(\d+),\s*priority:\s*\d+(?:,\s*available:\s*(yes|no))?\)\s*$",
                    line,
                )
                if not m:
                    continue
                pname, pdesc, sinks_s, sources_s, avail_s = m.groups()
                profiles[pname] = PulseProfile(
                    name=pname,
                    description=pdesc.strip(),
                    sinks=int(sinks_s),
                    sources=int(sources_s),
                    available=(avail_s != "no"),
                )

        bt_mac = _extract_bt_mac(card_name, props) if ("bluez" in card_name.lower() or props.get("device.bus") == "bluetooth") else ""
        cards.append(
            PulseCard(
                card_id=card_id,
                name=card_name,
                active_profile=active_profile,
                profiles=profiles,
                bluetooth_mac=bt_mac,
            )
        )
    return cards


def select_bluetooth_profile(card: PulseCard, *, need_mic: bool) -> str | None:
    """Choose the best available PulseAudio profile on a Bluetooth card."""
    available = {name: p for name, p in card.profiles.items() if p.available and name != "off"}
    if not available:
        return None

    if need_mic:
        for candidate in _DUPLEX_PROFILE_PRIORITY:
            prof = available.get(candidate)
            if prof and prof.sources >= 1:
                return candidate
        # Fallback to any available profile exposing a microphone source.
        for name, prof in available.items():
            if prof.sources >= 1:
                return name
        return None

    # Speaker-only: prefer high-quality A2DP sink, fallback to HFP/HSP if needed.
    for candidate in _SPEAKER_ONLY_PROFILE_PRIORITY:
        prof = available.get(candidate)
        if prof and prof.sinks >= 1:
            return candidate
    for candidate in _DUPLEX_PROFILE_PRIORITY:
        prof = available.get(candidate)
        if prof and prof.sinks >= 1:
            return candidate
    for name, prof in available.items():
        if prof.sinks >= 1:
            return name
    return None


def parse_device_id(device_id: str) -> tuple[str, str]:
    """Split ``transport:value`` device identifier.

    Bare PulseAudio names (legacy/manual) are accepted as ``usb`` or ``bt``.
    """
    raw = str(device_id or "").strip()
    if not raw:
        raise ValueError("未选择音频设备")
    if raw.startswith("bt:"):
        return "bluetooth", normalize_mac(raw[3:])
    if raw.startswith("usb:"):
        target = raw[4:].strip()
        if not target:
            raise ValueError("USB 音频设备标识为空")
        return "usb", target
    if raw.startswith("internal:"):
        target = raw[9:].strip()
        if not target:
            raise ValueError("板载音频设备标识为空")
        return "internal", target
    if raw.startswith(("bluez_source.", "bluez_sink.", "bluez_input.", "bluez_output.")):
        mac = _extract_bt_mac(raw, {})
        if mac:
            return "bluetooth", mac
    return "usb", raw


class PulseAudioBackend:
    """Subprocess wrapper around ``pactl`` with automatic host server resolution."""

    def __init__(self, config: dict[str, Any] | None = None) -> None:
        cfg = config or {}
        self._configured_server = str(os.environ.get("PULSE_SERVER") or cfg.get("pulse_server") or "auto").strip()
        self._uid = int(os.environ.get("PULSE_UID", cfg.get("pulse_uid", 1000)))
        self._gid = int(os.environ.get("PULSE_GID", cfg.get("pulse_gid", 1000)))
        self.include_internal = bool(cfg.get("include_internal", False))
        self._lock = threading.RLock()
        self._resolved_server: str | None = None
        self._resolved_uid: int | None = None
        self._resolved_gid: int | None = None

    def _creds_for_candidate(self, candidate: str) -> tuple[int, int]:
        if candidate.startswith("unix:"):
            sock_path = candidate[5:]
            try:
                st = os.stat(sock_path)
                return int(st.st_uid), int(st.st_gid)
            except OSError:
                pass
        return self._uid, self._gid

    def subprocess_user_kwargs(self, *, uid: int | None = None, gid: int | None = None) -> dict[str, int]:
        if os.geteuid() == 0:
            eff_uid = uid if uid is not None else (self._resolved_uid if self._resolved_uid is not None else self._uid)
            eff_gid = gid if gid is not None else (self._resolved_gid if self._resolved_gid is not None else self._gid)
            return {"user": eff_uid, "group": eff_gid}
        return {}

    def resolved_uid(self) -> int:
        with self._lock:
            return self._resolved_uid if self._resolved_uid is not None else self._uid

    def _candidate_servers(self) -> list[str]:
        if self._configured_server and self._configured_server != "auto":
            return [self._configured_server]
        candidates = [f"unix:/run/user/{self._uid}/pulse/native"]
        for path in sorted(glob.glob("/run/user/*/pulse/native")):
            uri = f"unix:{path}"
            if uri not in candidates:
                candidates.append(uri)
        for path in sorted(glob.glob("/tmp/pulse-*/native")):
            uri = f"unix:{path}"
            if uri not in candidates:
                candidates.append(uri)
        return candidates

    def _clean_env(self, server: str) -> dict[str, str]:
        env = {**os.environ, "LC_ALL": "C", "PULSE_SERVER": server}
        # Drop PULSE_COOKIE if it points to a missing/non-file path so PulseAudio
        # uses Unix socket peer-credential auth cleanly under PULSE_UID/PULSE_GID.
        cookie = env.get("PULSE_COOKIE", "")
        if cookie and not os.path.isfile(cookie):
            env.pop("PULSE_COOKIE", None)
        return env

    def resolve_server(self, *, force: bool = False) -> str:
        with self._lock:
            if self._resolved_server and not force:
                return self._resolved_server
        failures: list[str] = []
        for candidate in self._candidate_servers():
            env = self._clean_env(candidate)
            cand_uid, cand_gid = self._creds_for_candidate(candidate)
            try:
                proc = subprocess.run(
                    ["pactl", "info"],
                    env=env,
                    timeout=1.5,
                    capture_output=True,
                    text=True,
                    **self.subprocess_user_kwargs(uid=cand_uid, gid=cand_gid),
                )
            except (OSError, subprocess.SubprocessError) as exc:
                failures.append(f"{candidate}: {exc}")
                continue
            if proc.returncode == 0:
                with self._lock:
                    self._resolved_server = candidate
                    self._resolved_uid = cand_uid
                    self._resolved_gid = cand_gid
                return candidate
            failures.append(f"{candidate}: {(proc.stderr or '').strip()[:120]}")
        raise RuntimeError("无法连接宿主机 PulseAudio 服务: " + "; ".join(failures))

    def subprocess_env(self) -> dict[str, str]:
        return self._clean_env(self.resolve_server())

    def pactl(self, *args: str, timeout: float = _PACTL_TIMEOUT_S) -> str:
        last_exc: Exception | None = None
        for attempt in range(2):
            server = self.resolve_server(force=(attempt > 0))
            env = self._clean_env(server)
            try:
                proc = subprocess.run(
                    ["pactl", *args],
                    env=env,
                    timeout=timeout,
                    capture_output=True,
                    text=True,
                    check=True,
                    **self.subprocess_user_kwargs(),
                )
                return proc.stdout
            except subprocess.CalledProcessError as exc:
                last_exc = exc
                stderr = (exc.stderr or "").strip()
                if attempt == 0 and ("Connection refused" in stderr or "Connection failure" in stderr):
                    continue
                raise RuntimeError(f"pactl {' '.join(args)} 失败: {stderr or exc}") from exc
            except (OSError, subprocess.SubprocessError) as exc:
                last_exc = exc
                if attempt == 0:
                    continue
                raise RuntimeError(f"pactl {' '.join(args)} 失败: {exc}") from exc
        raise RuntimeError(f"pactl {' '.join(args)} 失败: {last_exc}")

    def has_bluetooth_module(self) -> bool:
        try:
            out = self.pactl("list", "short", "modules", timeout=1.5)
        except Exception:
            return False
        lower = out.lower()
        return any(
            token in lower
            for token in ("module-bluetooth-discover", "module-bluez5-discover", "module-bluez5-device")
        )

    def list_sources(self) -> list[PulseEndpoint]:
        return parse_pulse_endpoints(
            self.pactl("list", "sources"), "source", include_internal=self.include_internal
        )

    def list_sinks(self) -> list[PulseEndpoint]:
        return parse_pulse_endpoints(
            self.pactl("list", "sinks"), "sink", include_internal=self.include_internal
        )

    def list_cards(self) -> list[PulseCard]:
        return parse_pulse_cards(self.pactl("list", "cards"))

    def set_card_profile(self, card_name: str, profile: str) -> None:
        self.pactl("set-card-profile", card_name, profile, timeout=3.0)

    def set_source_mute(self, source_name: str, muted: bool) -> None:
        self.pactl("set-source-mute", source_name, "1" if muted else "0", timeout=1.5)


class AudioCoordinator:
    """Shared coordinator between ``ext_mic`` and ``ext_speaker`` cards.

    Handles:
    - Unified USB + Bluetooth enumeration & role filtering;
    - On-demand Bluetooth pairing / connection;
    - Shared ``bluez_card`` HFP/HSP vs A2DP profile arbitration so a single
      Bluetooth headset/speakerphone can be used simultaneously as both mic
      and speaker without one card kicking the other off.
    """

    def __init__(
        self,
        audio_config: dict[str, Any] | None = None,
        *,
        pulse: Any | None = None,
        bluetooth: BluetoothAudioManager | None = None,
        refresh_event: threading.Event | None = None,
    ) -> None:
        cfg = audio_config or {}
        bt_cfg = cfg.get("bluetooth") or {}
        self.pulse = pulse if pulse is not None else PulseAudioBackend(cfg)
        self.bluetooth = bluetooth if bluetooth is not None else BluetoothAudioManager(bt_cfg)
        self._card_wait_timeout_s = float(bt_cfg.get("card_wait_timeout_s", 6.0))
        self._usb_poll_s = float(cfg.get("hotplug_poll_s", 5.0))
        self._bt_scan_interval_s = float(bt_cfg.get("background_scan_interval_s", 60.0))
        env_auto = os.environ.get("AUTO_ENABLE_BLUETOOTH_AUDIO")
        if env_auto is not None:
            self._auto_enable_host_bt = env_auto.strip().lower() not in ("0", "false", "no", "off")
        else:
            self._auto_enable_host_bt = bool(bt_cfg.get("auto_enable_host", True))
        self._refresh_event = refresh_event
        self._lock = threading.RLock()
        self._bt_mic_leases: dict[str, set[str]] = {}
        self._bt_speaker_leases: dict[str, set[str]] = {}
        self._bt_prev_profile: dict[str, str] = {}
        self._bt_speaker_rebind: dict[str, dict[str, Callable[[PulseEndpoint], None]]] = {}
        self._bt_card_locks: dict[str, threading.Lock] = {}
        self._bt_pair_locks: dict[str, threading.Lock] = {}
        self._bt_pair_tasks: dict[str, threading.Thread] = {}
        self._bt_pair_status: dict[str, dict[str, Any]] = {}
        self._listeners: list[Callable[[], None]] = []
        self._latest_role_data: dict[str, tuple[list[dict[str, str]], list[dict[str, Any]], dict[str, Any]]] = {}
        self._monitor_owners: set[str] = set()
        self._watch_stop = threading.Event()
        self._watch_thread: threading.Thread | None = None
        self._last_snapshot: Any = None
        self._last_bt_scan: float = 0.0

    def add_change_listener(self, callback: Callable[[], None]) -> None:
        with self._lock:
            if callback not in self._listeners:
                self._listeners.append(callback)

    def has_active_bluetooth_streams(self) -> bool:
        with self._lock:
            return bool(self._bt_mic_leases or self._bt_speaker_leases)

    def acquire_monitor(self, owner: str) -> None:
        """Reference-counted start of the shared background discovery monitor."""
        with self._lock:
            self._monitor_owners.add(owner)
        self.start_background_monitor()

    def release_monitor(self, owner: str) -> None:
        """Stop the shared background monitor only after every card has stopped."""
        should_stop = False
        with self._lock:
            self._monitor_owners.discard(owner)
            should_stop = not self._monitor_owners
        if should_stop:
            self.stop_background_monitor()

    def start_background_monitor(self) -> None:
        with self._lock:
            if self._watch_thread is not None and self._watch_thread.is_alive():
                return
            self._watch_stop.clear()
            self._watch_thread = threading.Thread(
                target=self._monitor_loop,
                name="jetson-audio-discovery",
                daemon=True,
            )
            self._watch_thread.start()

    def stop_background_monitor(self) -> None:
        self._watch_stop.set()
        with self._lock:
            t = self._watch_thread
            self._watch_thread = None
        if t is not None and t.is_alive():
            t.join(timeout=2.0)

    def _notify_device_change(self) -> None:
        with self._lock:
            listeners = list(self._listeners)
        for cb in listeners:
            try:
                cb()
            except Exception as exc:
                log.debug("[audio] change listener error: %s", exc)
        if self._refresh_event is not None:
            self._refresh_event.set()

    def get_cached_role_devices(
        self, role: str
    ) -> tuple[list[dict[str, str]], list[dict[str, Any]], dict[str, Any]] | None:
        with self._lock:
            entry = self._latest_role_data.get(role)
            if entry is None:
                return None
            opts, recs, diag = entry
            return list(opts), list(recs), dict(diag)

    def poll_once(self, *, allow_bt_scan: bool = True) -> bool:
        """Refresh USB + Bluetooth discovery once; return True if visible options changed."""
        now = time.monotonic()
        should_scan_bt = (
            allow_bt_scan
            and self.bluetooth.enabled
            and self._bt_scan_interval_s > 0
            and not self.has_active_bluetooth_streams()
            and (self._last_bt_scan == 0.0 or (now - self._last_bt_scan) >= self._bt_scan_interval_s)
        )
        if should_scan_bt:
            self._last_bt_scan = now
            self.bluetooth.list_devices(role=None, scan=True)

        mic_res = self.list_role_devices("mic", scan_bluetooth=False)
        spk_res = self.list_role_devices("speaker", scan_bluetooth=False)
        mic_opts, _, _ = mic_res
        spk_opts, _, _ = spk_res
        snap = (
            tuple((o["const"], o["title"]) for o in mic_opts),
            tuple((o["const"], o["title"]) for o in spk_opts),
        )
        changed = False
        with self._lock:
            self._latest_role_data["mic"] = mic_res
            self._latest_role_data["speaker"] = spk_res
            if self._last_snapshot is not None and snap != self._last_snapshot:
                changed = True
            elif self._last_snapshot is None and (snap[0] or snap[1]):
                changed = True
            self._last_snapshot = snap
        if changed:
            self._notify_device_change()
        return changed

    def _monitor_loop(self) -> None:
        # On stock JetPack 6 hosts, automatically enable bluetoothd audio plugins
        # and pulseaudio-module-bluetooth once if not already active (non-blocking).
        if self._auto_enable_host_bt and self.bluetooth.enabled:
            try:
                res = self.auto_enable_host_bluetooth_audio()
                log.info("[audio] host bluetooth audio check: %s", res.get("status"))
            except Exception as exc:
                log.warning("[audio] auto_enable_host_bluetooth_audio error: %s", exc)
        # Initial scan right after startup so nearby Bluetooth speakers appear immediately.
        try:
            self.poll_once(allow_bt_scan=True)
        except Exception as exc:
            log.debug("[audio] initial background discovery failed: %s", exc)
        while not self._watch_stop.wait(max(1.0, self._usb_poll_s)):
            try:
                self.poll_once(allow_bt_scan=True)
            except Exception as exc:
                log.debug("[audio] background discovery failed: %s", exc)

    def bluetooth_audio_diagnostics(self) -> dict[str, Any]:
        bt_ready = self.bluetooth.check_readiness()
        pa_bt_module = self.pulse.has_bluetooth_module()
        warnings: list[str] = []
        if not bt_ready.available and bt_ready.error:
            warnings.append(bt_ready.error)
        if bt_ready.adapter_found and not pa_bt_module:
            warnings.append(
                "宿主机 PulseAudio 未加载蓝牙音频模块（缺少 pulseaudio-module-bluetooth），"
                "请先在 Jetson 宿主机运行 deploy/enable_bluetooth_audio.sh"
            )
        return {
            "bluetooth_ready": bt_ready.available and pa_bt_module,
            "bluez": bt_ready.to_dict(),
            "pulseaudio_bluetooth_module": pa_bt_module,
            "warnings": warnings,
        }

    def auto_enable_host_bluetooth_audio(
        self,
        *,
        script_path: str | None = None,
        timeout_s: float = 120.0,
        runner: Callable[..., Any] | None = None,
    ) -> dict[str, Any]:
        """Ensure host Bluetooth audio (bluetoothd plugins + pulseaudio-module-bluetooth) is enabled.

        Safe and idempotent: returns immediately when already enabled; when running
        in a privileged ``pid: host`` container with ``nsenter``, invokes
        ``enable_bluetooth_audio.sh`` on the host once and refreshes device listings.
        """
        if not self.bluetooth.enabled:
            return {"status": "disabled"}

        diag = self.bluetooth_audio_diagnostics()
        if diag["bluetooth_ready"]:
            return {"status": "already_ready", "diagnostics": diag}
        if not (diag.get("bluez") or {}).get("adapter_found"):
            return {"status": "no_adapter", "diagnostics": diag}

        candidates = [script_path] if script_path else [
            "/deploy/enable_bluetooth_audio.sh",
            str(os.path.join(os.path.dirname(__file__), "deploy", "enable_bluetooth_audio.sh")),
        ]
        resolved_script = next((p for p in candidates if p and os.path.isfile(p)), None)
        if not resolved_script:
            return {"status": "script_missing", "diagnostics": diag}

        try:
            with open(resolved_script, "r", encoding="utf-8") as fh:
                script_body = fh.read()
        except OSError as exc:
            return {"status": "error", "error": str(exc), "diagnostics": diag}

        resolved_uid_fn = getattr(self.pulse, "resolved_uid", None)
        pulse_uid = str(resolved_uid_fn() if callable(resolved_uid_fn) else getattr(self.pulse, "_uid", 1000))
        cmd = ["nsenter", "-t", "1", "-m", "-u", "-i", "-n", "-p", "--", "bash", "-s", "--", pulse_uid]
        run_fn = runner or subprocess.run
        log.info("[audio] host Bluetooth audio not ready; running bootstrap via nsenter (uid=%s)", pulse_uid)
        try:
            proc = run_fn(
                cmd,
                input=script_body,
                text=True,
                capture_output=True,
                timeout=timeout_s,
                check=False,
            )
        except Exception as exc:
            log.warning("[audio] host Bluetooth audio bootstrap failed to start: %s", exc)
            return {"status": "error", "error": str(exc), "diagnostics": diag}

        after = self.bluetooth_audio_diagnostics()
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or f"exit code {proc.returncode}").strip()[-300:]
            log.warning("[audio] host Bluetooth audio bootstrap failed (rc=%s): %s", proc.returncode, err)
            return {"status": "error", "returncode": proc.returncode, "error": err, "diagnostics": after}

        log.info("[audio] host Bluetooth audio bootstrap completed (ready=%s)", after["bluetooth_ready"])
        # Re-probe audio + Bluetooth so UI warnings clear immediately.
        try:
            self.poll_once(allow_bt_scan=True)
        except Exception:
            self._notify_device_change()
        return {"status": "enabled" if after["bluetooth_ready"] else "incomplete", "diagnostics": after}

    def list_role_devices(
        self, role: str, *, scan_bluetooth: bool = False
    ) -> tuple[list[dict[str, str]], list[dict[str, Any]], dict[str, Any]]:
        """Enumerate USB and Bluetooth audio devices suitable for ``role`` (``mic`` | ``speaker``)."""
        if role not in ("mic", "speaker"):
            raise ValueError(f"Unsupported role: {role!r}")

        pulse_error = ""
        pulse_endpoints: list[PulseEndpoint] = []
        try:
            pulse_endpoints = self.pulse.list_sources() if role == "mic" else self.pulse.list_sinks()
        except Exception as exc:
            pulse_error = str(exc)

        bt_devices, bt_error = self.bluetooth.list_devices(role=role, scan=scan_bluetooth)
        bt_by_mac = {d.address: d for d in bt_devices}

        options: list[dict[str, str]] = []
        records: list[dict[str, Any]] = []
        seen_ids: set[str] = set()

        # 1. USB (and optionally internal) PulseAudio endpoints first.
        for ep in pulse_endpoints:
            if ep.transport == "bluetooth":
                continue
            if ep.device_id in seen_ids:
                continue
            seen_ids.add(ep.device_id)
            options.append({"const": ep.device_id, "title": ep.display_title()})
            records.append(ep.to_dict())

        # 2. Connected Bluetooth PulseAudio endpoints not yet in BlueZ filtered cache.
        for ep in pulse_endpoints:
            if ep.transport != "bluetooth" or not ep.bluetooth_mac:
                continue
            if ep.device_id in seen_ids:
                continue
            seen_ids.add(ep.device_id)
            bt_dev = bt_by_mac.get(ep.bluetooth_mac)
            title = bt_dev.display_title() if bt_dev else ep.display_title()
            options.append({"const": ep.device_id, "title": title})
            rec = bt_dev.to_dict() if bt_dev else ep.to_dict()
            rec["pulse_name"] = ep.pulse_name
            records.append(rec)

        # 3. Remaining Bluetooth audio devices (connected on another profile, paired, or newly scanned).
        for bt_dev in bt_devices:
            if bt_dev.device_id in seen_ids:
                continue
            seen_ids.add(bt_dev.device_id)
            options.append({"const": bt_dev.device_id, "title": bt_dev.display_title()})
            records.append(bt_dev.to_dict())

        diag: dict[str, Any] = {
            "pulse_error": pulse_error,
            "bluetooth_error": bt_error,
            "usb_count": sum(1 for r in records if r.get("transport") == "usb"),
            "bluetooth_count": sum(1 for r in records if r.get("transport") == "bluetooth"),
        }
        if self.bluetooth.enabled:
            diag["bluetooth_host"] = self.bluetooth_audio_diagnostics()
        return options, records, diag

    def ensure_bluetooth_paired_if_needed(self, device_id: str) -> dict[str, Any] | None:
        """Pair and connect immediately if ``device_id`` points to an unpaired Bluetooth device."""
        transport, target = parse_device_id(device_id)
        if transport != "bluetooth":
            return None
        known = self.bluetooth.get_known_device(target)
        if known is not None and known.paired and known.connected:
            return {"paired": True, "connected": True, "address": target, "name": known.name}
        bt_diag = self.bluetooth_audio_diagnostics()
        if not bt_diag["bluetooth_ready"]:
            raise RuntimeError("；".join(bt_diag["warnings"]) or "宿主机蓝牙音频未就绪")
        dev = self._ensure_bt_connected_serialized(target)
        return {"paired": dev.paired, "connected": dev.connected, "address": dev.address, "name": dev.name}

    def trigger_bluetooth_pair_async(self, device_id: str) -> dict[str, Any] | None:
        """Start Bluetooth pairing/connection in the background so MCP ``config`` returns immediately."""
        transport, target = parse_device_id(device_id)
        if transport != "bluetooth":
            return None
        known = self.bluetooth.get_known_device(target)
        if known is not None and known.paired and known.connected:
            return {"state": "connected", "paired": True, "connected": True, "address": target, "name": known.name}

        bt_diag = self.bluetooth_audio_diagnostics()
        if not bt_diag["bluetooth_ready"]:
            raise RuntimeError("；".join(bt_diag["warnings"]) or "宿主机蓝牙音频未就绪")

        with self._lock:
            existing = self._bt_pair_tasks.get(target)
            if existing is not None and existing.is_alive():
                return {"state": "pairing", "address": target}
            self._bt_pair_status[target] = {"state": "pairing", "address": target}

            def _worker():
                try:
                    dev = self._ensure_bt_connected_serialized(target)
                    with self._lock:
                        self._bt_pair_status[target] = {
                            "state": "connected" if dev.connected else "paired",
                            "paired": dev.paired,
                            "connected": dev.connected,
                            "address": dev.address,
                            "name": dev.name,
                        }
                except Exception as exc:
                    log.warning("[audio] async Bluetooth pair/connect failed for %s: %s", target, exc)
                    with self._lock:
                        self._bt_pair_status[target] = {
                            "state": "error",
                            "address": target,
                            "error": str(exc),
                        }
                finally:
                    with self._lock:
                        self._bt_pair_tasks.pop(target, None)
                    try:
                        self.poll_once(allow_bt_scan=False)
                    except Exception:
                        self._notify_device_change()

            t = threading.Thread(target=_worker, name=f"jetson-bt-pair-{target[-5:]}", daemon=True)
            self._bt_pair_tasks[target] = t
            t.start()
        return {"state": "pairing", "address": target}

    def get_bluetooth_pair_status(self, device_id: str) -> dict[str, Any] | None:
        try:
            transport, target = parse_device_id(device_id)
        except ValueError:
            return None
        if transport != "bluetooth":
            return None
        with self._lock:
            status = self._bt_pair_status.get(target)
            return dict(status) if status is not None else None

    def acquire_mic(self, device_id: str, instance_id: str) -> PulseEndpoint:
        transport, target = parse_device_id(device_id)
        if transport != "bluetooth":
            return self._resolve_usb_endpoint("source", target)
        return self._acquire_bluetooth("mic", target, instance_id)

    def acquire_speaker(
        self,
        device_id: str,
        instance_id: str,
        *,
        rebind_cb: Callable[[PulseEndpoint], None] | None = None,
    ) -> PulseEndpoint:
        transport, target = parse_device_id(device_id)
        if transport != "bluetooth":
            return self._resolve_usb_endpoint("sink", target)
        return self._acquire_bluetooth("speaker", target, instance_id, rebind_cb=rebind_cb)

    def _card_lock(self, mac: str) -> threading.Lock:
        with self._lock:
            lock = self._bt_card_locks.get(mac)
            if lock is None:
                lock = threading.Lock()
                self._bt_card_locks[mac] = lock
            return lock

    def _pair_lock(self, mac: str) -> threading.Lock:
        with self._lock:
            lock = self._bt_pair_locks.get(mac)
            if lock is None:
                lock = threading.Lock()
                self._bt_pair_locks[mac] = lock
            return lock

    def _ensure_bt_connected_serialized(self, mac: str) -> BluetoothAudioDevice:
        """Serialize BlueZ pair/connect per MAC so concurrent cards do not race on the same headset."""
        with self._pair_lock(mac):
            known = self.bluetooth.get_known_device(mac)
            if known is not None and known.paired and known.connected:
                return known
            return self.bluetooth.ensure_paired_and_connected(mac)

    def release_mic(self, device_id: str, instance_id: str) -> None:
        try:
            transport, target = parse_device_id(device_id)
        except ValueError:
            return
        if transport != "bluetooth":
            return
        restore_prev: str | None = None
        with self._lock:
            leases = self._bt_mic_leases.get(target)
            if leases:
                leases.discard(instance_id)
                if not leases:
                    self._bt_mic_leases.pop(target, None)
            restore_prev = self._pop_restore_profile_locked(target)
        if restore_prev:
            self._restore_profile_unlocked(target, restore_prev)

    def release_speaker(self, device_id: str, instance_id: str) -> None:
        try:
            transport, target = parse_device_id(device_id)
        except ValueError:
            return
        if transport != "bluetooth":
            return
        restore_prev: str | None = None
        with self._lock:
            leases = self._bt_speaker_leases.get(target)
            if leases:
                leases.discard(instance_id)
                if not leases:
                    self._bt_speaker_leases.pop(target, None)
            cbs = self._bt_speaker_rebind.get(target)
            if cbs:
                cbs.pop(instance_id, None)
                if not cbs:
                    self._bt_speaker_rebind.pop(target, None)
            restore_prev = self._pop_restore_profile_locked(target)
        if restore_prev:
            self._restore_profile_unlocked(target, restore_prev)

    def _resolve_usb_endpoint(self, kind: str, pulse_name: str) -> PulseEndpoint:
        endpoints = self.pulse.list_sources() if kind == "source" else self.pulse.list_sinks()
        for ep in endpoints:
            if ep.pulse_name == pulse_name:
                return ep
        label = "麦克风" if kind == "source" else "扬声器"
        raise RuntimeError(f"所选 USB {label} 当前不可用 ({pulse_name})，请检查设备连接并重新检测")

    def _find_bt_card(self, mac: str) -> PulseCard | None:
        suffix = mac_to_pulse_suffix(mac)
        for card in self.pulse.list_cards():
            if card.bluetooth_mac == mac or suffix in card.name.upper():
                return card
        return None

    def _wait_bt_card(self, mac: str) -> PulseCard:
        deadline = time.monotonic() + self._card_wait_timeout_s
        while True:
            card = self._find_bt_card(mac)
            if card is not None:
                return card
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"蓝牙设备 {mac} 已连接，但在 PulseAudio 中未出现音频设备节点；"
                    "请确认宿主机已安装 pulseaudio-module-bluetooth 并启用 bluetoothd 音频插件"
                )
            time.sleep(0.25)

    def _wait_bt_endpoint(self, kind: str, mac: str, *, timeout_s: float = 4.0) -> PulseEndpoint:
        deadline = time.monotonic() + timeout_s
        while True:
            endpoints = self.pulse.list_sources() if kind == "source" else self.pulse.list_sinks()
            for ep in endpoints:
                if ep.transport == "bluetooth" and ep.bluetooth_mac == mac:
                    return ep
            if time.monotonic() >= deadline:
                label = "麦克风输入 (source)" if kind == "source" else "扬声器输出 (sink)"
                raise RuntimeError(f"蓝牙设备 {mac} 未暴露 PulseAudio {label}，该设备可能不支持此音频模式")
            time.sleep(0.2)

    def _acquire_bluetooth(
        self,
        role: str,
        mac: str,
        instance_id: str,
        *,
        rebind_cb: Callable[[PulseEndpoint], None] | None = None,
    ) -> PulseEndpoint:
        bt_diag = self.bluetooth_audio_diagnostics()
        if not bt_diag["bluetooth_ready"]:
            raise RuntimeError("；".join(bt_diag["warnings"]) or "宿主机蓝牙音频未就绪")

        # Serialize BlueZ Pair/Trust/Connect per MAC outside the profile card lock so
        # two cards starting on the same unpaired headset do not invoke Pair() twice.
        self._ensure_bt_connected_serialized(mac)

        # Serialize PulseAudio profile operations per Bluetooth MAC only; never hold
        # the coordinator-wide self._lock across blocking pactl subprocess waits.
        rebind_targets: list[tuple[Callable[[PulseEndpoint], None], PulseEndpoint]] = []
        with self._card_lock(mac):
            card = self._wait_bt_card(mac)
            with self._lock:
                need_mic = (role == "mic") or bool(self._bt_mic_leases.get(mac))
                if mac not in self._bt_prev_profile and card.active_profile:
                    self._bt_prev_profile[mac] = card.active_profile

            desired_profile = select_bluetooth_profile(card, need_mic=need_mic)
            if not desired_profile:
                if need_mic:
                    raise RuntimeError(
                        f"蓝牙设备 {mac} 没有可用的通话/麦克风 Profile（HFP/HSP），无法作为麦克风使用"
                    )
                raise RuntimeError(f"蓝牙设备 {mac} 没有可用的播放 Profile，无法作为扬声器使用")

            profile_changed = card.active_profile != desired_profile
            if profile_changed:
                log.info(
                    "[audio] switching Bluetooth card %s profile %s -> %s (need_mic=%s)",
                    card.name,
                    card.active_profile,
                    desired_profile,
                    need_mic,
                )
                self.pulse.set_card_profile(card.name, desired_profile)

            endpoint = self._wait_bt_endpoint("source" if role == "mic" else "sink", mac)

            speaker_cbs: list[Callable[[PulseEndpoint], None]] = []
            with self._lock:
                if role == "mic":
                    self._bt_mic_leases.setdefault(mac, set()).add(instance_id)
                    if profile_changed and self._bt_speaker_rebind.get(mac):
                        speaker_cbs = list(self._bt_speaker_rebind[mac].values())
                else:
                    self._bt_speaker_leases.setdefault(mac, set()).add(instance_id)
                    if rebind_cb is not None:
                        self._bt_speaker_rebind.setdefault(mac, {})[instance_id] = rebind_cb

            if speaker_cbs:
                try:
                    new_sink = self._wait_bt_endpoint("sink", mac, timeout_s=3.0)
                    rebind_targets = [(cb, new_sink) for cb in speaker_cbs]
                except Exception as exc:
                    log.warning("[audio] failed to resolve HFP sink after profile switch for %s: %s", mac, exc)

        for cb, new_sink in rebind_targets:
            try:
                cb(new_sink)
            except Exception as exc:
                log.warning("[audio] speaker rebind callback failed for %s: %s", mac, exc)

        return endpoint

    def _pop_restore_profile_locked(self, mac: str) -> str | None:
        if self._bt_mic_leases.get(mac) or self._bt_speaker_leases.get(mac):
            return None
        prev = self._bt_prev_profile.pop(mac, None)
        if not prev or prev == "off":
            return None
        return prev

    def _restore_profile_unlocked(self, mac: str, prev: str) -> None:
        with self._card_lock(mac):
            with self._lock:
                # Re-check in case another lease arrived while waiting for the card lock.
                if self._bt_mic_leases.get(mac) or self._bt_speaker_leases.get(mac):
                    self._bt_prev_profile.setdefault(mac, prev)
                    return
            try:
                card = self._find_bt_card(mac)
                if (
                    card is not None
                    and card.active_profile != prev
                    and prev in card.profiles
                    and card.profiles[prev].available
                ):
                    self.pulse.set_card_profile(card.name, prev)
            except Exception as exc:
                log.debug("[audio] restoring profile %s on %s skipped: %s", prev, mac, exc)
