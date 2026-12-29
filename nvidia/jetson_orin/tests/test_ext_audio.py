"""Tests for multi-instance ext_mic and ext_speaker cards (USB + Bluetooth pairing & duplex)."""

from __future__ import annotations

from contextlib import contextmanager
import io
import struct
import threading
from types import SimpleNamespace
import time
import unittest

from nvidia.jetson_orin.bluetooth_audio import BluetoothAudioDevice, BluetoothAudioManager, BluetoothReadiness
from nvidia.jetson_orin.ext_audio import (
    ExtMicPlugin,
    ExtSpeakerPlugin,
    PCM_FORMAT,
    scale_pcm_s16le,
    validate_volume,
)
from nvidia.jetson_orin.pulse_audio import AudioCoordinator, PulseCard, PulseEndpoint, PulseProfile


class _FakePipeProcess:
    def __init__(self, sink_name: str):
        self.sink_name = sink_name
        self.written = bytearray()
        self._closed = False
        self.stdin = self

    def write(self, data):
        if self._closed:
            raise BrokenPipeError("closed")
        self.written.extend(data)
        return len(data)

    def flush(self):
        pass

    def close(self):
        self._closed = True

    def poll(self):
        return 0 if self._closed else None

    def terminate(self):
        self._closed = True

    def wait(self, timeout=None):
        return 0

    def kill(self):
        self._closed = True


class _Harness:
    def __init__(self):
        self.bt_mac = "AA:BB:CC:DD:EE:FF"
        self.paired = False
        self.connected = False
        self.pair_calls = []
        self.scan_calls = 0
        self.active_profile = "a2dp_sink"

        harness = self

        class _Pulse:
            def has_bluetooth_module(self):
                return True

            def list_sources(self):
                eps = [
                    PulseEndpoint(
                        kind="source",
                        pulse_name="alsa_input.usb-Combo_USB-00.mono-fallback",
                        pulse_id=1,
                        display_name="Combo USB Mic",
                        transport="usb",
                        muted=False,
                    )
                ]
                if harness.connected and harness.active_profile == "headset_head_unit":
                    eps.append(
                        PulseEndpoint(
                            kind="source",
                            pulse_name=f"bluez_source.{harness.bt_mac.replace(':', '_')}.headset_head_unit",
                            pulse_id=2,
                            display_name="BT Headset",
                            transport="bluetooth",
                            bluetooth_mac=harness.bt_mac,
                            muted=False,
                        )
                    )
                return eps

            def list_sinks(self):
                eps = [
                    PulseEndpoint(
                        kind="sink",
                        pulse_name="alsa_output.usb-Combo_USB-00.analog-stereo",
                        pulse_id=11,
                        display_name="Combo USB Speaker",
                        transport="usb",
                    )
                ]
                if harness.connected:
                    eps.append(
                        PulseEndpoint(
                            kind="sink",
                            pulse_name=f"bluez_sink.{harness.bt_mac.replace(':', '_')}.{harness.active_profile}",
                            pulse_id=12,
                            display_name="BT Headset",
                            transport="bluetooth",
                            bluetooth_mac=harness.bt_mac,
                        )
                    )
                return eps

            def list_cards(self):
                if not harness.connected:
                    return []
                return [
                    PulseCard(
                        card_id=9,
                        name=f"bluez_card.{harness.bt_mac.replace(':', '_')}",
                        active_profile=harness.active_profile,
                        bluetooth_mac=harness.bt_mac,
                        profiles={
                            "a2dp_sink": PulseProfile("a2dp_sink", "A2DP", 1, 0, True),
                            "headset_head_unit": PulseProfile("headset_head_unit", "HFP", 1, 1, True),
                        },
                    )
                ]

            def set_card_profile(self, card_name, profile):
                harness.active_profile = profile

        class _BtBackend:
            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                if not harness.paired:
                    return []
                return [
                    BluetoothAudioDevice(
                        address=harness.bt_mac,
                        name="BT Headset",
                        paired=harness.paired,
                        trusted=harness.paired,
                        connected=harness.connected,
                        supports_mic=True,
                        supports_speaker=True,
                        kind="headset",
                    )
                ]

            def scan_devices(self, *, scan_timeout_s=5.0):
                harness.scan_calls += 1
                return [
                    BluetoothAudioDevice(
                        address=harness.bt_mac,
                        name="BT Headset",
                        paired=harness.paired,
                        trusted=harness.paired,
                        connected=harness.connected,
                        rssi=-45,
                        supports_mic=True,
                        supports_speaker=True,
                        kind="headset",
                    )
                ]

            def pair_and_connect(self, mac, **kwargs):
                harness.pair_calls.append(mac)
                harness.paired = True
                harness.connected = True
                return self.scan_devices()[0]

        self.coordinator = AudioCoordinator({}, pulse=_Pulse(), bluetooth=BluetoothAudioManager({}, backend=_BtBackend()))


class ExtAudioCardsTests(unittest.TestCase):
    def test_pcm_volume_scaling_is_symmetric_and_perceptual(self):
        samples = struct.pack("<4h", 1000, -1000, 100, -100)
        self.assertEqual(scale_pcm_s16le(samples, 100), samples)
        self.assertEqual(scale_pcm_s16le(samples, 0), bytes(8))
        # Quadratic perceptual curve: 50% -> 25% linear amplitude (-12 dB).
        half = struct.unpack("<4h", scale_pcm_s16le(samples, 50))
        self.assertEqual(half, (250, -250, 25, -25))
        self.assertEqual(validate_volume(50), 50)
        self.assertEqual(validate_volume(50.0), 50)
        self.assertEqual(validate_volume("25"), 25)
        with self.assertRaises(ValueError):
            validate_volume(True)
        with self.assertRaises(ValueError):
            validate_volume(101)

    def test_config_schema_keys_match_implemented_config_keys(self):
        h = _Harness()
        mic = ExtMicPlugin({}, "jetson_orin", None, h.coordinator)
        spk = ExtSpeakerPlugin({}, "jetson_orin", None, h.coordinator)
        self.assertEqual(set(mic.get_tool()["configSchema"]["properties"]), ExtMicPlugin.CONFIG_KEYS)
        self.assertEqual(set(spk.get_tool()["configSchema"]["properties"]), ExtSpeakerPlugin.CONFIG_KEYS)

    def test_detect_and_auto_pair_on_config_save_scheme_a(self):
        h = _Harness()
        mic = ExtMicPlugin({}, "jetson_orin", None, h.coordinator)
        tool = mic.get_tool()
        self.assertTrue(tool["multiInstance"])
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["configSchema"]["properties"]["device_index"]["x-options-action"], "detect")

        # 1. Saving empty config before selecting a device does not trigger pairing.
        cfg_before_detect = mic.dispatch("config", {"instance_id": "m1", "device_index": ""})
        self.assertTrue(cfg_before_detect["adapter_ok"])
        self.assertEqual(h.pair_calls, [])

        # 2. On-demand detect scans nearby Bluetooth audio devices and lists unpaired headset.
        res_bt = mic.dispatch("detect", {"instance_id": "m1"})
        self.assertEqual(h.scan_calls, 1)
        bt_opts = [o for o in res_bt["options"]["device_index"] if o["const"] == f"bt:{h.bt_mac}"]
        self.assertEqual(len(bt_opts), 1)
        self.assertIn("未配对", bt_opts[0]["title"])

        # 3. Selecting the unpaired Bluetooth headset and saving triggers async pairing (non-blocking).
        saved = mic.dispatch("config", {"instance_id": "m1", "device_index": f"bt:{h.bt_mac}"})
        self.assertEqual(saved["status"], "ok")
        self.assertTrue(saved["adapter_ok"])
        self.assertEqual(saved["bluetooth"]["state"], "pairing")
        deadline = time.monotonic() + 2.0
        while not (h.paired and h.connected) and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(h.pair_calls, [h.bt_mac])
        self.assertTrue(h.paired and h.connected)

        # 4. Re-saving unchanged config does NOT re-pair.
        mic.dispatch("config", {"instance_id": "m1", "device_index": f"bt:{h.bt_mac}"})
        self.assertEqual(len(h.pair_calls), 1)

    def test_simultaneous_mic_and_speaker_on_same_bluetooth_device_rebinds_cleanly(self):
        h = _Harness()
        h.paired = True
        h.connected = True

        published_frames = []

        @contextmanager
        def _fake_pub(ros2, suffix, topic):
            def pub(frame: bytes):
                published_frames.append((topic, frame))

            yield pub

        def _fake_capture(cap, emit):
            emit(b"\x01\x00" * 512)
            while not cap.cancel.is_set():
                cap.cancel.wait(0.05)

        subscribers = {}

        def _fake_sub(ros2, iid, topic, cb):
            subscribers[iid] = cb
            return SimpleNamespace(close=lambda: subscribers.pop(iid, None)), None

        spawned_players = []

        def _fake_player(endpoint, sess):
            p = _FakePipeProcess(endpoint.pulse_name)
            spawned_players.append(p)
            return p

        mic = ExtMicPlugin({}, "jetson_orin", None, h.coordinator, publisher_factory=_fake_pub, capture_runner=_fake_capture)
        spk = ExtSpeakerPlugin({}, "jetson_orin", None, h.coordinator, subscriber_factory=_fake_sub, player_factory=_fake_player)

        # Speaker waiting_for_input when input_topic is absent.
        waiting = spk.dispatch("start", {"instance_id": "s1", "device_index": f"bt:{h.bt_mac}"})
        self.assertEqual(waiting["state"], "waiting_for_input")

        # 1. Start speaker on Bluetooth headset (starts on A2DP sink).
        s_res = spk.dispatch("start", {"instance_id": "s1", "device_index": f"bt:{h.bt_mac}", "input_topic": "/tts/audio"})
        self.assertEqual(s_res["state"], "running")
        self.assertEqual(s_res["pulse_device"], f"bluez_sink.{h.bt_mac.replace(':', '_')}.a2dp_sink")

        # Feed PCM chunk + invalid chunks (EOF, wrong format, odd bytes).
        subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=b"__EOF__"))
        subscribers["s1"](SimpleNamespace(format="audio/other", data=b"\x10\x00" * 16))
        subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=b"\x01"))
        subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=b"\x10\x00" * 32))

        deadline = time.monotonic() + 1.5
        while len(spawned_players[0].written) == 0 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(len(spawned_players[0].written), 64)

        # 2. Start mic on the SAME Bluetooth headset -> promotes card to HFP and rebinds speaker!
        m_res = mic.dispatch("start", {"instance_id": "m1", "device_index": f"bt:{h.bt_mac}"})
        self.assertEqual(m_res["state"], "running")
        self.assertEqual(m_res["topic_out"][0]["topic"], "/jetson_orin/ext_mic/m1/audio")
        self.assertEqual(h.active_profile, "headset_head_unit")
        self.assertTrue(len(published_frames) >= 1)

        # Wait for playback loop to apply rebind and spawn new HFP player.
        deadline = time.monotonic() + 1.5
        while len(spawned_players) < 2 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(len(spawned_players), 2)
        self.assertEqual(spawned_players[1].sink_name, f"bluez_sink.{h.bt_mac.replace(':', '_')}.headset_head_unit")

        # Volume control works live BOTH with explicit instance_id AND when
        # instance_id is omitted (as sent by Agent Core's canvas execute button).
        vol_res = spk.dispatch("set_volume", {"volume": 50})
        self.assertEqual(vol_res["volume"], 50)
        self.assertEqual(spk.dispatch("get_volume", {})["volume"], 50)
        self.assertEqual(spk.dispatch("info", {"instance_id": "s1"})["volume"], 50)
        subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=struct.pack("<4h", 1000, -1000, 200, -200)))
        deadline = time.monotonic() + 1.5
        while len(spawned_players[1].written) == 0 and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(struct.unpack("<4h", bytes(spawned_players[1].written)), (250, -250, 50, -50))

        # Clean shutdown of both cards.
        self.assertEqual(mic.dispatch("stop", {"instance_id": "m1"})["state"], "idle")
        self.assertEqual(spk.dispatch("stop", {"instance_id": "s1"})["state"], "idle")
        self.assertEqual(h.active_profile, "a2dp_sink")

    def test_shared_monitor_refcount_and_no_instance_stop_isolation(self):
        h = _Harness()
        mic = ExtMicPlugin({}, "jetson_orin", None, h.coordinator)
        spk = ExtSpeakerPlugin({}, "jetson_orin", None, h.coordinator)
        mic.start()
        spk.start()
        try:
            # Stopping all instances of mic via dispatch does NOT close mic or stop shared monitor.
            mic.dispatch("stop", {})
            self.assertFalse(mic._closed)
            self.assertIn("ext_mic", h.coordinator._monitor_owners)

            # Stopping mic plugin still keeps shared monitor alive for ext_speaker.
            mic.stop()
            self.assertNotIn("ext_mic", h.coordinator._monitor_owners)
            self.assertIn("ext_speaker", h.coordinator._monitor_owners)
        finally:
            spk.stop()
        self.assertEqual(h.coordinator._monitor_owners, set())

    def test_rebind_during_closed_stdin_value_error_keeps_speaker_running(self):
        h = _Harness()
        h.paired = True
        h.connected = True
        subscribers = {}

        def _fake_sub(ros2, iid, topic, cb):
            subscribers[iid] = cb
            return SimpleNamespace(close=lambda: subscribers.pop(iid, None)), None

        spawned = []
        write_entered = threading.Event()
        release_write = threading.Event()

        class _RacingPlayer(_FakePipeProcess):
            def write(self, data):
                if len(spawned) == 1:
                    write_entered.set()
                    release_write.wait(timeout=2.0)
                    raise ValueError("I/O operation on closed file")
                return super().write(data)

        def _player_factory(endpoint, sess):
            p = _RacingPlayer(endpoint.pulse_name)
            spawned.append(p)
            return p

        spk = ExtSpeakerPlugin({}, "jetson_orin", None, h.coordinator, subscriber_factory=_fake_sub, player_factory=_player_factory)
        spk.dispatch("start", {"instance_id": "s1", "device_index": f"bt:{h.bt_mac}", "input_topic": "/tts"})
        try:
            subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=b"\x01\x00" * 16))
            self.assertTrue(write_entered.wait(timeout=2.0))

            # Trigger rebind while playback thread is mid-write and raise ValueError on old stdin.
            new_sink = PulseEndpoint(
                kind="sink",
                pulse_name=f"bluez_sink.{h.bt_mac.replace(':', '_')}.headset_head_unit",
                pulse_id=99,
                display_name="BT Headset",
                transport="bluetooth",
                bluetooth_mac=h.bt_mac,
            )
            spk._request_rebind(spk._sessions["s1"], new_sink)
            release_write.set()

            deadline = time.monotonic() + 2.0
            while len(spawned) < 2 and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(len(spawned), 2)
            self.assertEqual(spk.dispatch("info", {"instance_id": "s1"})["state"], "running")

            # Subsequent audio plays on the rebound HFP sink without error.
            subscribers["s1"](SimpleNamespace(format=PCM_FORMAT, data=b"\x02\x00" * 16))
            deadline = time.monotonic() + 1.5
            while len(spawned[1].written) == 0 and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(len(spawned[1].written), 32)
            self.assertEqual(spk.dispatch("info", {"instance_id": "s1"})["state"], "running")
        finally:
            spk.stop()

    def test_multi_speaker_set_volume_requires_instance_id(self):
        h = _Harness()
        h.paired = True
        h.connected = True

        def _fake_sub(ros2, iid, topic, cb):
            return SimpleNamespace(close=lambda: None), None

        spk = ExtSpeakerPlugin(
            {},
            "jetson_orin",
            None,
            h.coordinator,
            subscriber_factory=_fake_sub,
            player_factory=lambda ep, sess: _FakePipeProcess(ep.pulse_name),
        )
        try:
            spk.dispatch("start", {"instance_id": "s1", "device_index": f"bt:{h.bt_mac}", "input_topic": "/tts1"})
            spk.dispatch("start", {"instance_id": "s2", "device_index": "usb:alsa_output.usb-Combo_USB-00.analog-stereo", "input_topic": "/tts2"})
            with self.assertRaises(ValueError):
                spk.dispatch("set_volume", {"volume": 40})
            res = spk.dispatch("set_volume", {"instance_id": "s2", "volume": 40})
            self.assertEqual(res["volume"], 40)
            self.assertEqual(spk.dispatch("info", {"instance_id": "s1"})["volume"], 100)
        finally:
            spk.stop()

    def test_speaker_start_returns_promptly_when_bluetooth_connect_is_slow(self):
        h = _Harness()
        pair_started = threading.Event()
        pair_release = threading.Event()
        orig_pair = h.coordinator.bluetooth._backend.pair_and_connect

        def _slow_pair(mac, **kwargs):
            pair_started.set()
            pair_release.wait(timeout=5.0)
            return orig_pair(mac, **kwargs)

        h.coordinator.bluetooth._backend.pair_and_connect = _slow_pair
        spk = ExtSpeakerPlugin(
            {},
            "jetson_orin",
            None,
            h.coordinator,
            subscriber_factory=lambda ros2, iid, topic, cb: (SimpleNamespace(close=lambda: None), None),
            player_factory=lambda ep, sess: _FakePipeProcess(ep.pulse_name),
        )
        try:
            t0 = time.monotonic()
            res = spk.dispatch("start", {"instance_id": "s_slow", "device_index": f"bt:{h.bt_mac}", "input_topic": "/tts"})
            elapsed = time.monotonic() - t0
            self.assertTrue(pair_started.is_set())
            self.assertLess(elapsed, 2.8)
            self.assertEqual(res["state"], "running")
            self.assertEqual(res["readiness"], "starting")
        finally:
            pair_release.set()
            spk.stop()

    def test_background_audio_discovery_populates_unpaired_bt_speaker_and_notifies_core(self):
        h = _Harness()
        refresh_event = threading.Event()
        h.coordinator._refresh_event = refresh_event
        spk = ExtSpeakerPlugin({}, "jetson_orin", None, h.coordinator)
        # Before background scan, unpaired Bluetooth speaker is not in tool options yet.
        spk._refresh_cached(scan_bluetooth=False, force=True)
        before_consts = [o["const"] for o in spk.get_tool()["configSchema"]["properties"]["device_index"]["oneOf"]]
        self.assertNotIn(f"bt:{h.bt_mac}", before_consts)

        # Background poll scans Bluetooth, updates speaker tool options, and signals registration refresh.
        changed = h.coordinator.poll_once(allow_bt_scan=True)
        self.assertTrue(changed)
        self.assertTrue(refresh_event.is_set())
        after_consts = [o["const"] for o in spk.get_tool()["configSchema"]["properties"]["device_index"]["oneOf"]]
        self.assertIn(f"bt:{h.bt_mac}", after_consts)


if __name__ == "__main__":
    unittest.main()
