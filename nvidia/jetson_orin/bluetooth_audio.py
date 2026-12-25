"""BlueZ D-Bus audio device discovery, filtering, and Just-Works pairing for Jetson Orin.

Talks directly to the host's ``bluetoothd`` over ``/var/run/dbus/system_bus_socket``
so ``ext_mic`` and ``ext_speaker`` cards can discover, filter, pair, trust, and
connect Bluetooth audio peripherals from inside the driver container.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import logging
import os
import re
import threading
import time
from typing import Any

log = logging.getLogger(__name__)

# Standard Bluetooth 16-bit audio profile UUID prefixes (lowercase 128-bit base).
UUID_AUDIO_SOURCE = "0000110a"
UUID_AUDIO_SINK = "0000110b"
UUID_AVRCP_TARGET = "0000110c"
UUID_AVRCP = "0000110e"
UUID_HEADSET = "00001108"
UUID_HEADSET_AG = "00001112"
UUID_HEADSET_HS = "00001131"
UUID_HANDSFREE = "0000111e"
UUID_HANDSFREE_AG = "0000111f"

# Adapter A2DP audio UUIDs: PulseAudio registers 1108/111f even when bluetoothd
# runs with `--noplugin=audio,a2dp,avrcp`, whereas 110a (Audio Source) is only
# advertised when BlueZ's a2dp/audio plugin is actually active.
ADAPTER_A2DP_UUID_PREFIXES = frozenset({
    UUID_AUDIO_SOURCE,
    UUID_AUDIO_SINK,
})

ADAPTER_AUDIO_UUID_PREFIXES = frozenset({
    UUID_AUDIO_SOURCE,
    UUID_AUDIO_SINK,
    UUID_HEADSET,
    UUID_HEADSET_AG,
    UUID_HANDSFREE,
    UUID_HANDSFREE_AG,
})

# Bluetooth Class of Device (CoD) constants.
_MAJOR_COMPUTER = 0x01
_MAJOR_PHONE = 0x02
_MAJOR_AUDIO_VIDEO = 0x04
_MAJOR_PERIPHERAL = 0x05
_MAJOR_IMAGING = 0x06
_MAJOR_TOY = 0x08
_MAJOR_HEALTH = 0x09

_REJECTED_MAJOR_CLASSES = frozenset({
    _MAJOR_COMPUTER,
    _MAJOR_PHONE,
    _MAJOR_PERIPHERAL,
    _MAJOR_IMAGING,
    _MAJOR_TOY,
    _MAJOR_HEALTH,
})

# Service class bits in the 24-bit CoD value.
_SVC_RENDERING = 1 << 18
_SVC_CAPTURING = 1 << 19
_SVC_AUDIO = 1 << 21

# Audio/Video minor device classes (bits 7..2).
_MINOR_WEARABLE_HEADSET = 0x01
_MINOR_HANDSFREE = 0x02
_MINOR_MICROPHONE = 0x04
_MINOR_LOUDSPEAKER = 0x05
_MINOR_HEADPHONES = 0x06
_MINOR_PORTABLE_AUDIO = 0x07
_MINOR_CAR_AUDIO = 0x08
_MINOR_HIFI_AUDIO = 0x0A

_MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(?:[:-][0-9A-Fa-f]{2}){5}$")
_MAC_UNDERSCORE_RE = re.compile(r"^[0-9A-Fa-f]{2}(?:_[0-9A-Fa-f]{2}){5}$")
_AGENT_PATH = "/com/phanthy/jetson_orin/bt_agent"


def normalize_mac(value: str) -> str:
    """Normalize a Bluetooth MAC address to uppercase colon-separated format."""
    text = str(value or "").strip()
    if _MAC_UNDERSCORE_RE.fullmatch(text):
        text = text.replace("_", ":")
    elif _MAC_RE.fullmatch(text):
        text = text.replace("-", ":")
    else:
        raise ValueError(f"Invalid Bluetooth MAC address: {value!r}")
    return text.upper()


def mac_to_pulse_suffix(mac: str) -> str:
    return normalize_mac(mac).replace(":", "_")


def _looks_like_mac(text: str) -> bool:
    s = str(text or "").strip()
    return bool(_MAC_RE.fullmatch(s) or _MAC_UNDERSCORE_RE.fullmatch(s))


def _uuid_prefix(uuid: str) -> str:
    return str(uuid or "").strip().lower()[:8]


@dataclass(frozen=True)
class BluetoothAudioDevice:
    address: str
    name: str
    paired: bool = False
    trusted: bool = False
    connected: bool = False
    rssi: int | None = None
    device_class: int | None = None
    icon: str = ""
    uuids: tuple[str, ...] = ()
    supports_mic: bool = False
    supports_speaker: bool = False
    may_have_mic: bool = False
    kind: str = "audio"  # headset | mic | speaker | headphones | audio
    object_path: str = ""

    @property
    def device_id(self) -> str:
        return f"bt:{self.address}"

    def matches_role(self, role: str) -> bool:
        if role == "speaker":
            return self.supports_speaker
        if role == "mic":
            if self.supports_mic:
                return True
            # Before pairing, many headphones/earbuds have not completed SDP
            # so their HFP UUID is unknown until paired; keep them selectable.
            return self.may_have_mic and not self.paired
        raise ValueError(f"Unknown audio role: {role!r}")

    def status_label(self) -> str:
        if self.connected:
            return "已连接"
        if self.paired:
            return "已配对"
        return "未配对"

    def kind_label(self) -> str:
        return {
            "headset": "耳麦",
            "mic": "麦克风",
            "speaker": "音箱",
            "headphones": "耳机",
            "audio": "音频",
        }.get(self.kind, "音频")

    def display_title(self) -> str:
        rssi_part = f", {self.rssi} dBm" if (not self.connected and self.rssi is not None) else ""
        return f"[蓝牙·{self.status_label()}·{self.kind_label()}] {self.name} ({self.address}{rssi_part})"

    def to_dict(self) -> dict[str, Any]:
        return {
            "device_id": self.device_id,
            "transport": "bluetooth",
            "address": self.address,
            "name": self.name,
            "paired": self.paired,
            "trusted": self.trusted,
            "connected": self.connected,
            "rssi": self.rssi,
            "kind": self.kind,
            "supports_mic": self.supports_mic,
            "supports_speaker": self.supports_speaker,
        }


@dataclass(frozen=True)
class BluetoothReadiness:
    available: bool
    adapter_found: bool = False
    adapter_powered: bool = False
    bluetoothd_audio_enabled: bool = False
    error: str = ""
    adapter_address: str = ""
    adapter_uuids: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "available": self.available,
            "adapter_found": self.adapter_found,
            "adapter_powered": self.adapter_powered,
            "bluetoothd_audio_enabled": self.bluetoothd_audio_enabled,
            "adapter_address": self.adapter_address,
            "error": self.error,
        }


def classify_bt_device(props: dict[str, Any], *, object_path: str = "") -> BluetoothAudioDevice | None:
    """Classify a BlueZ ``org.bluez.Device1`` property map as an audio peripheral.

    Returns ``None`` for non-audio devices (phones, PCs, keyboards, mice,
    unnamed BLE beacons) so card dropdowns only present suitable audio targets.
    """
    raw_addr = props.get("Address")
    if not raw_addr:
        return None
    try:
        address = normalize_mac(str(raw_addr))
    except ValueError:
        return None

    paired = bool(props.get("Paired", False))
    trusted = bool(props.get("Trusted", False))
    connected = bool(props.get("Connected", False))
    raw_name = str(props.get("Name") or "").strip()
    raw_alias = str(props.get("Alias") or "").strip()
    display_name = raw_name or (raw_alias if raw_alias and not _looks_like_mac(raw_alias) else "")

    # Skip unnamed transient BLE advertisements during discovery.
    if not display_name:
        if not (paired or connected):
            return None
        display_name = address

    raw_class = props.get("Class")
    device_class = int(raw_class) if isinstance(raw_class, int) and not isinstance(raw_class, bool) else None
    icon = str(props.get("Icon") or "").strip().lower()
    raw_uuids = props.get("UUIDs") or ()
    uuids = tuple(str(u).strip().lower() for u in raw_uuids if u)
    uuid_prefixes = {_uuid_prefix(u) for u in uuids}

    major_class = ((device_class >> 8) & 0x1F) if device_class is not None else None
    minor_class = ((device_class >> 2) & 0x3F) if device_class is not None else None

    # Explicitly reject phones, laptops, keyboards, printers, toys, medical devices.
    if major_class in _REJECTED_MAJOR_CLASSES:
        return None

    supports_mic = False
    supports_speaker = False
    may_have_mic = False
    kind = "audio"

    # 1. Evaluate Class of Device (available during inquiry before pairing).
    if major_class == _MAJOR_AUDIO_VIDEO:
        if minor_class in (_MINOR_WEARABLE_HEADSET, _MINOR_HANDSFREE, _MINOR_CAR_AUDIO):
            supports_mic = True
            supports_speaker = True
            kind = "headset"
        elif minor_class == _MINOR_MICROPHONE:
            supports_mic = True
            kind = "mic"
        elif minor_class == _MINOR_HEADPHONES:
            supports_speaker = True
            may_have_mic = True
            kind = "headphones"
        elif minor_class in (_MINOR_LOUDSPEAKER, _MINOR_PORTABLE_AUDIO, _MINOR_HIFI_AUDIO):
            supports_speaker = True
            kind = "speaker"
        elif minor_class == 0x00:
            if device_class & _SVC_RENDERING:
                supports_speaker = True
            if device_class & _SVC_CAPTURING:
                supports_mic = True
            if (device_class & _SVC_AUDIO) and not (supports_mic or supports_speaker):
                supports_speaker = True
                may_have_mic = True

        if device_class is not None and (device_class & _SVC_CAPTURING):
            supports_mic = True
            if supports_speaker:
                kind = "headset"
        if device_class is not None and (device_class & _SVC_RENDERING):
            supports_speaker = True

    # 2. Evaluate advertised / cached service UUIDs.
    has_hfp_hsp = bool(uuid_prefixes.intersection({UUID_HANDSFREE, UUID_HEADSET, UUID_HEADSET_HS}))
    has_a2dp_sink = UUID_AUDIO_SINK in uuid_prefixes
    has_a2dp_source = UUID_AUDIO_SOURCE in uuid_prefixes

    if has_hfp_hsp:
        supports_mic = True
        supports_speaker = True
        kind = "headset" if kind != "mic" else "mic"
    if has_a2dp_sink:
        supports_speaker = True
        if kind == "audio":
            kind = "speaker"
    if has_a2dp_source and major_class in (None, 0x00, _MAJOR_AUDIO_VIDEO, 0x1F):
        # Some dedicated Bluetooth microphones expose Audio Source without HFP.
        if not has_a2dp_sink and icon in ("", "audio-input-microphone", "audio-card"):
            supports_mic = True
            if kind == "audio":
                kind = "mic"

    # 3. Evaluate BlueZ Icon hint.
    if icon == "audio-headset":
        supports_mic = True
        supports_speaker = True
        kind = "headset"
    elif icon == "audio-input-microphone":
        supports_mic = True
        kind = "mic"
    elif icon == "audio-headphones":
        supports_speaker = True
        if not uuids:
            may_have_mic = True
        if kind == "audio":
            kind = "headphones"
    elif icon in ("audio-speakers", "audio-card"):
        supports_speaker = True
        if kind == "audio":
            kind = "speaker"

    # If SDP UUIDs are present and explicitly contain A2DP Sink without HFP/HSP
    # and without a mic CoD/icon, do not offer a speaker-only device as a mic.
    if uuids and has_a2dp_sink and not has_hfp_hsp and not supports_mic:
        may_have_mic = False

    if not (supports_mic or supports_speaker):
        return None

    raw_rssi = props.get("RSSI")
    rssi = int(raw_rssi) if isinstance(raw_rssi, int) and not isinstance(raw_rssi, bool) else None

    return BluetoothAudioDevice(
        address=address,
        name=display_name,
        paired=paired,
        trusted=trusted,
        connected=connected,
        rssi=rssi,
        device_class=device_class,
        icon=icon,
        uuids=uuids,
        supports_mic=supports_mic,
        supports_speaker=supports_speaker,
        may_have_mic=may_have_mic,
        kind=kind,
        object_path=object_path,
    )


def evaluate_adapter_readiness(adapter_props: dict[str, Any] | None) -> BluetoothReadiness:
    """Assess whether the host BlueZ adapter is ready for Bluetooth audio."""
    if not adapter_props:
        return BluetoothReadiness(
            available=False,
            adapter_found=False,
            error="未检测到宿主机蓝牙适配器（请确认宿主机 bluetooth.service 已运行且容器已挂载 /var/run/dbus/system_bus_socket）",
        )
    powered = bool(adapter_props.get("Powered", False))
    address = str(adapter_props.get("Address") or "")
    uuids = tuple(str(u).strip().lower() for u in (adapter_props.get("UUIDs") or ()) if u)
    prefixes = {_uuid_prefix(u) for u in uuids}
    # Require A2DP (110a/110b) on the adapter: HFP/HSP (1108/111f) can be
    # registered by PulseAudio even while bluetoothd has --noplugin=audio,a2dp,avrcp.
    audio_enabled = bool(prefixes.intersection(ADAPTER_A2DP_UUID_PREFIXES))
    if not audio_enabled:
        return BluetoothReadiness(
            available=False,
            adapter_found=True,
            adapter_powered=powered,
            bluetoothd_audio_enabled=False,
            adapter_address=address,
            adapter_uuids=uuids,
            error=(
                "宿主机 bluetoothd 禁用了音频插件（JetPack 6 默认带 --noplugin=audio,a2dp,avrcp），"
                "请先在 Jetson 宿主机运行 deploy/enable_bluetooth_audio.sh"
            ),
        )
    return BluetoothReadiness(
        available=True,
        adapter_found=True,
        adapter_powered=powered,
        bluetoothd_audio_enabled=True,
        adapter_address=address,
        adapter_uuids=uuids,
    )


def _unwrap_variant(value: Any) -> Any:
    """Recursively unwrap dbus-next Variant objects into plain Python types."""
    if hasattr(value, "value") and hasattr(value, "signature"):
        return _unwrap_variant(value.value)
    if isinstance(value, dict):
        return {k: _unwrap_variant(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_unwrap_variant(v) for v in value]
    return value


def _sort_bt_devices(devices: list[BluetoothAudioDevice]) -> list[BluetoothAudioDevice]:
    return sorted(
        devices,
        key=lambda d: (
            0 if d.connected else (1 if d.paired else 2),
            -(d.rssi if d.rssi is not None else -999),
            d.name.lower(),
            d.address,
        ),
    )


class DbusBluezBackend:
    """Synchronous facade over BlueZ D-Bus using ``dbus-next``."""

    def __init__(self, *, dbus_socket: str = "/var/run/dbus/system_bus_socket") -> None:
        self._dbus_socket = dbus_socket
        # Serializes short D-Bus round-trips only; never held across discovery sleeps.
        self._lock = threading.RLock()
        self._scan_lock = threading.Lock()
        self._scan_interrupt = threading.Event()

    def _run_async(self, coro, *, timeout_s: float) -> Any:
        async def runner():
            return await asyncio.wait_for(coro, timeout=timeout_s)

        return asyncio.run(runner())

    async def _connect_bus(self):
        from dbus_next import BusType
        from dbus_next.aio import MessageBus

        if self._dbus_socket and not os.path.exists(self._dbus_socket):
            raise RuntimeError(
                f"系统 D-Bus socket 不存在 ({self._dbus_socket})，请在部署配置中挂载宿主机 D-Bus"
            )
        return await MessageBus(bus_type=BusType.SYSTEM).connect()

    async def _managed_objects(self, bus) -> dict[str, dict[str, dict[str, Any]]]:
        introspection = await bus.introspect("org.bluez", "/")
        obj = bus.get_proxy_object("org.bluez", "/", introspection)
        mgr = obj.get_interface("org.freedesktop.DBus.ObjectManager")
        raw = await mgr.call_get_managed_objects()
        return _unwrap_variant(raw)

    def _pick_adapter(self, objects: dict[str, dict[str, dict[str, Any]]]) -> tuple[str | None, dict[str, Any] | None]:
        adapters = [
            (path, ifaces["org.bluez.Adapter1"])
            for path, ifaces in sorted(objects.items())
            if "org.bluez.Adapter1" in ifaces
        ]
        if not adapters:
            return None, None
        for path, props in adapters:
            if props.get("Powered"):
                return path, props
        return adapters[0]

    def _extract_devices(self, objects: dict[str, dict[str, dict[str, Any]]]) -> list[BluetoothAudioDevice]:
        found: list[BluetoothAudioDevice] = []
        for path, ifaces in objects.items():
            props = ifaces.get("org.bluez.Device1")
            if not props:
                continue
            dev = classify_bt_device(props, object_path=path)
            if dev is not None:
                found.append(dev)
        return _sort_bt_devices(found)

    def check_readiness(self, *, timeout_s: float = 3.0) -> BluetoothReadiness:
        async def _impl():
            bus = await self._connect_bus()
            try:
                objects = await self._managed_objects(bus)
                _, adapter_props = self._pick_adapter(objects)
                return evaluate_adapter_readiness(adapter_props)
            finally:
                bus.disconnect()

        with self._lock:
            try:
                return self._run_async(_impl(), timeout_s=timeout_s)
            except ImportError as exc:
                return BluetoothReadiness(available=False, error=f"缺少 dbus-next 依赖: {exc}")
            except Exception as exc:
                return BluetoothReadiness(available=False, error=f"无法访问宿主机蓝牙服务: {exc}")

    def list_devices(self, *, timeout_s: float = 3.0) -> list[BluetoothAudioDevice]:
        async def _impl():
            bus = await self._connect_bus()
            try:
                objects = await self._managed_objects(bus)
                return self._extract_devices(objects)
            finally:
                bus.disconnect()

        with self._lock:
            return self._run_async(_impl(), timeout_s=timeout_s)

    def _start_discovery_rpc(self) -> tuple[str, bool]:
        async def _impl():
            from dbus_next import Variant

            bus = await self._connect_bus()
            try:
                objects = await self._managed_objects(bus)
                adapter_path, adapter_props = self._pick_adapter(objects)
                if not adapter_path or adapter_props is None:
                    raise RuntimeError("未检测到宿主机蓝牙适配器")

                intro = await bus.introspect("org.bluez", adapter_path)
                adapter_obj = bus.get_proxy_object("org.bluez", adapter_path, intro)
                adapter_iface = adapter_obj.get_interface("org.bluez.Adapter1")
                props_iface = adapter_obj.get_interface("org.freedesktop.DBus.Properties")

                if not adapter_props.get("Powered", False):
                    await props_iface.call_set("org.bluez.Adapter1", "Powered", Variant("b", True))
                    await asyncio.sleep(0.3)

                started = False
                try:
                    try:
                        await adapter_iface.call_set_discovery_filter({"Transport": Variant("s", "auto")})
                    except Exception:
                        pass
                    await adapter_iface.call_start_discovery()
                    started = True
                except Exception as exc:
                    if "InProgress" not in str(exc):
                        raise
                return adapter_path, started
            finally:
                bus.disconnect()

        with self._lock:
            return self._run_async(_impl(), timeout_s=5.0)

    def _stop_discovery_and_collect_rpc(self, adapter_path: str, started: bool) -> list[BluetoothAudioDevice]:
        async def _impl():
            bus = await self._connect_bus()
            try:
                if started and adapter_path:
                    try:
                        intro = await bus.introspect("org.bluez", adapter_path)
                        adapter_obj = bus.get_proxy_object("org.bluez", adapter_path, intro)
                        adapter_iface = adapter_obj.get_interface("org.bluez.Adapter1")
                        await adapter_iface.call_stop_discovery()
                    except Exception:
                        pass
                objects = await self._managed_objects(bus)
                return self._extract_devices(objects)
            finally:
                bus.disconnect()

        with self._lock:
            return self._run_async(_impl(), timeout_s=5.0)

    def scan_devices(self, *, scan_timeout_s: float = 4.0) -> list[BluetoothAudioDevice]:
        """Run a BlueZ inquiry without holding ``self._lock`` during the wait window.

        ``check_readiness()``, ``list_devices()``, and ``pair_and_connect()`` remain
        unblocked while the scan sleeps; ``pair_and_connect()`` also interrupts the
        sleep early so discovery stops before pairing starts.
        """
        duration = max(1.0, min(float(scan_timeout_s), 20.0))
        with self._scan_lock:
            self._scan_interrupt.clear()
            adapter_path, started = self._start_discovery_rpc()
            try:
                self._scan_interrupt.wait(timeout=duration)
            finally:
                devices = self._stop_discovery_and_collect_rpc(adapter_path, started)
            return devices

    def pair_and_connect(
        self,
        mac: str,
        *,
        pair_timeout_s: float = 20.0,
        connect_timeout_s: float = 12.0,
    ) -> BluetoothAudioDevice:
        target = normalize_mac(mac)
        # Wake any sleeping background inquiry so BlueZ stops discovery before Pair().
        self._scan_interrupt.set()

        async def _impl():
            from dbus_next import DBusError, Variant
            from dbus_next.service import ServiceInterface, method

            def _dbus_sig(method_dec, annotations: dict[str, str]):
                """Attach exact D-Bus signature annotations independent of PEP 563."""
                def _wrap(fn):
                    fn.__annotations__ = dict(annotations)
                    return method_dec()(fn)
                return _wrap

            class _AutoPairAgent(ServiceInterface):
                """Scoped Just-Works agent that authorizes only the requested target device."""

                def __init__(self, allowed_device_path: str):
                    super().__init__("org.bluez.Agent1")
                    self._allowed = allowed_device_path

                def _check_target(self, device: str) -> None:
                    if device != self._allowed:
                        raise DBusError("org.bluez.Error.Rejected", "Unauthorized Bluetooth device")

                @_dbus_sig(method, {})
                def Release(self):
                    return None

                @_dbus_sig(method, {"device": "o", "return": "s"})
                def RequestPinCode(self, device):
                    self._check_target(device)
                    return "0000"

                @_dbus_sig(method, {"device": "o", "pincode": "s"})
                def DisplayPinCode(self, device, pincode):
                    self._check_target(device)
                    return None

                @_dbus_sig(method, {"device": "o", "return": "u"})
                def RequestPasskey(self, device):
                    self._check_target(device)
                    return 0

                @_dbus_sig(method, {"device": "o", "passkey": "u", "entered": "q"})
                def DisplayPasskey(self, device, passkey, entered):
                    self._check_target(device)
                    return None

                @_dbus_sig(method, {"device": "o", "passkey": "u"})
                def RequestConfirmation(self, device, passkey):
                    self._check_target(device)
                    return None

                @_dbus_sig(method, {"device": "o"})
                def RequestAuthorization(self, device):
                    self._check_target(device)
                    return None

                @_dbus_sig(method, {"device": "o", "uuid": "s"})
                def AuthorizeService(self, device, uuid):
                    self._check_target(device)
                    return None

                @_dbus_sig(method, {})
                def Cancel(self):
                    return None

            bus = await self._connect_bus()
            agent_registered = False
            agent_mgr = None
            try:
                objects = await self._managed_objects(bus)
                adapter_path, adapter_props = self._pick_adapter(objects)
                if not adapter_path or adapter_props is None:
                    raise RuntimeError("未检测到宿主机蓝牙适配器")

                readiness = evaluate_adapter_readiness(adapter_props)
                if not readiness.available:
                    raise RuntimeError(readiness.error)

                adapter_intro = await bus.introspect("org.bluez", adapter_path)
                adapter_obj = bus.get_proxy_object("org.bluez", adapter_path, adapter_intro)
                adapter_iface = adapter_obj.get_interface("org.bluez.Adapter1")
                adapter_props_iface = adapter_obj.get_interface("org.freedesktop.DBus.Properties")
                if not adapter_props.get("Powered", False):
                    await adapter_props_iface.call_set("org.bluez.Adapter1", "Powered", Variant("b", True))
                    await asyncio.sleep(0.3)

                dev_path, dev_props = self._find_device_in_objects(objects, target)
                if dev_path is None:
                    # Brief discovery in case BlueZ evicted an unpaired cache entry.
                    started = False
                    try:
                        await adapter_iface.call_start_discovery()
                        started = True
                    except Exception:
                        pass
                    try:
                        deadline = time.monotonic() + 4.0
                        while time.monotonic() < deadline and dev_path is None:
                            await asyncio.sleep(0.5)
                            objects = await self._managed_objects(bus)
                            dev_path, dev_props = self._find_device_in_objects(objects, target)
                    finally:
                        if started:
                            try:
                                await adapter_iface.call_stop_discovery()
                            except Exception:
                                pass

                if dev_path is None or dev_props is None:
                    raise RuntimeError(f"未找到蓝牙设备 {target}，请确认设备已开机且处于可发现/可连接状态后重新检测")

                # Register a target-scoped Just-Works Agent1 for our own Pair() call only.
                # Do NOT call RequestDefaultAgent so the host desktop's agent is never displaced.
                agent = _AutoPairAgent(dev_path)
                bus.export(_AGENT_PATH, agent)
                bluez_intro = await bus.introspect("org.bluez", "/org/bluez")
                bluez_obj = bus.get_proxy_object("org.bluez", "/org/bluez", bluez_intro)
                agent_mgr = bluez_obj.get_interface("org.bluez.AgentManager1")
                try:
                    await agent_mgr.call_register_agent(_AGENT_PATH, "NoInputNoOutput")
                    agent_registered = True
                except Exception as exc:
                    log.debug("[bluetooth] RegisterAgent note: %s", exc)

                dev_intro = await bus.introspect("org.bluez", dev_path)
                dev_obj = bus.get_proxy_object("org.bluez", dev_path, dev_intro)
                dev_iface = dev_obj.get_interface("org.bluez.Device1")
                dev_props_iface = dev_obj.get_interface("org.freedesktop.DBus.Properties")

                if not dev_props.get("Paired", False):
                    try:
                        await asyncio.wait_for(dev_iface.call_pair(), timeout=pair_timeout_s)
                    except Exception as exc:
                        if "AlreadyExists" not in str(exc):
                            raise RuntimeError(f"蓝牙设备 {target} 配对失败: {exc}") from exc

                if not dev_props.get("Trusted", False):
                    await dev_props_iface.call_set("org.bluez.Device1", "Trusted", Variant("b", True))

                # Re-check connected state after Pair() (some devices auto-connect on Pair).
                connected = bool(_unwrap_variant(await dev_props_iface.call_get("org.bluez.Device1", "Connected")))
                if not connected:
                    last_err: Exception | None = None
                    for attempt in range(2):
                        try:
                            await asyncio.wait_for(dev_iface.call_connect(), timeout=connect_timeout_s)
                            last_err = None
                            break
                        except Exception as exc:
                            last_err = exc
                            if attempt == 0:
                                await asyncio.sleep(0.6)
                    if last_err is not None:
                        raise RuntimeError(f"蓝牙设备 {target} 连接失败: {last_err}") from last_err

                objects = await self._managed_objects(bus)
                _, latest_props = self._find_device_in_objects(objects, target)
                classified = classify_bt_device(latest_props or dev_props, object_path=dev_path)
                if classified is not None:
                    return classified
                return BluetoothAudioDevice(
                    address=target,
                    name=str((latest_props or dev_props).get("Name") or (latest_props or dev_props).get("Alias") or target),
                    paired=True,
                    trusted=True,
                    connected=True,
                    supports_mic=True,
                    supports_speaker=True,
                    object_path=dev_path,
                )
            finally:
                if agent_registered and agent_mgr is not None:
                    try:
                        await agent_mgr.call_unregister_agent(_AGENT_PATH)
                    except Exception:
                        pass
                bus.disconnect()

        with self._lock:
            return self._run_async(_impl(), timeout_s=pair_timeout_s + connect_timeout_s + 10.0)

    def _find_device_in_objects(
        self, objects: dict[str, dict[str, dict[str, Any]]], mac: str
    ) -> tuple[str | None, dict[str, Any] | None]:
        for path, ifaces in objects.items():
            props = ifaces.get("org.bluez.Device1")
            if not props:
                continue
            raw_addr = props.get("Address")
            if raw_addr and str(raw_addr).strip().upper() == mac:
                return path, props
        return None, None


class BluetoothAudioManager:
    """High-level coordinator around BlueZ audio discovery, caching, and pairing."""

    def __init__(
        self,
        config: dict[str, Any] | None = None,
        *,
        backend: Any | None = None,
    ) -> None:
        cfg = config or {}
        self.enabled = bool(cfg.get("enabled", True))
        self.scan_timeout_s = float(cfg.get("scan_timeout_s", 5.0))
        self.pair_timeout_s = float(cfg.get("pair_timeout_s", 20.0))
        self.connect_timeout_s = float(cfg.get("connect_timeout_s", 12.0))
        self._scan_cache_ttl_s = float(cfg.get("scan_cache_ttl_s", 60.0))
        self._backend = backend if backend is not None else DbusBluezBackend()
        self._lock = threading.RLock()
        self._last_devices: dict[str, BluetoothAudioDevice] = {}
        self._scanned_devices: dict[str, tuple[float, BluetoothAudioDevice]] = {}
        self._last_readiness: BluetoothReadiness | None = None

    def check_readiness(self) -> BluetoothReadiness:
        if not self.enabled:
            return BluetoothReadiness(available=False, error="配置已禁用蓝牙音频")
        readiness = self._backend.check_readiness()
        with self._lock:
            self._last_readiness = readiness
        return readiness

    def list_devices(self, *, role: str | None = None, scan: bool = False) -> tuple[list[BluetoothAudioDevice], str]:
        if not self.enabled:
            return [], ""
        now = time.monotonic()
        try:
            devices = (
                self._backend.scan_devices(scan_timeout_s=self.scan_timeout_s)
                if scan
                else self._backend.list_devices()
            )
            error = ""
        except Exception as exc:
            log.warning("[bluetooth] %s failed: %s", "scan" if scan else "list", exc)
            with self._lock:
                devices = _sort_bt_devices(list(self._last_devices.values()))
            error = str(exc)
        else:
            with self._lock:
                if scan:
                    self._scanned_devices = {d.address: (now, d) for d in devices}
                    merged = {d.address: d for d in devices}
                else:
                    # Keep recently scanned unpaired devices visible between background scans
                    # while letting live BlueZ state overwrite paired/connected status.
                    merged = {}
                    for addr, (ts, sdev) in list(self._scanned_devices.items()):
                        if (now - ts) <= self._scan_cache_ttl_s:
                            merged[addr] = sdev
                        else:
                            self._scanned_devices.pop(addr, None)
                    for d in devices:
                        merged[d.address] = d
                devices = _sort_bt_devices(list(merged.values()))
                self._last_devices = merged
        if role:
            devices = [d for d in devices if d.matches_role(role)]
        return devices, error

    def get_known_device(self, mac: str) -> BluetoothAudioDevice | None:
        target = normalize_mac(mac)
        with self._lock:
            if target in self._last_devices:
                return self._last_devices[target]
        devices, _ = self.list_devices(scan=False)
        for dev in devices:
            if dev.address == target:
                return dev
        return None

    def ensure_paired_and_connected(self, mac: str) -> BluetoothAudioDevice:
        if not self.enabled:
            raise RuntimeError("配置已禁用蓝牙音频")
        target = normalize_mac(mac)
        dev = self._backend.pair_and_connect(
            target,
            pair_timeout_s=self.pair_timeout_s,
            connect_timeout_s=self.connect_timeout_s,
        )
        with self._lock:
            self._last_devices[dev.address] = dev
        return dev
