"""Tests for PulseAudio parsing and shared Bluetooth HFP/A2DP card arbitration."""

from __future__ import annotations

import unittest

from nvidia.jetson_orin.bluetooth_audio import BluetoothAudioDevice, BluetoothAudioManager, BluetoothReadiness
from nvidia.jetson_orin.pulse_audio import (
    AudioCoordinator,
    PulseCard,
    PulseEndpoint,
    PulseProfile,
    parse_pulse_cards,
    parse_pulse_endpoints,
    select_bluetooth_profile,
)

_SAMPLE_SOURCES = """Source #0
\tState: SUSPENDED
\tName: alsa_output.platform-sound.analog-stereo.monitor
\tDescription: Monitor of Built-in Audio Analog Stereo
\tMute: no
\tProperties:
\t\tdevice.class = "monitor"

Source #1
\tState: SUSPENDED
\tName: alsa_input.platform-sound.analog-stereo
\tDescription: Built-in Audio Analog Stereo
\tMute: no
\tProperties:
\t\tdevice.class = "sound"
\t\tdevice.bus = "platform"

Source #2
\tState: RUNNING
\tName: alsa_input.usb-Anker_PowerConf_S3-00.mono-fallback
\tDescription: Anker PowerConf S3 Mono
\tMute: yes
\tProperties:
\t\tdevice.class = "sound"
\t\tdevice.bus = "usb"
\t\tdevice.product.name = "Anker PowerConf S3"

Source #3
\tState: IDLE
\tName: bluez_source.AA_BB_CC_DD_EE_FF.headset_head_unit
\tDescription: Sony WH-1000XM5
\tMute: no
\tProperties:
\t\tdevice.class = "sound"
\t\tdevice.bus = "bluetooth"
\t\tdevice.string = "AA:BB:CC:DD:EE:FF"
"""

_SAMPLE_CARDS = """Card #5
\tName: bluez_card.AA_BB_CC_DD_EE_FF
\tDriver: module-bluez5-device.c
\tProperties:
\t\tdevice.bus = "bluetooth"
\t\tdevice.string = "AA:BB:CC:DD:EE:FF"
\tProfiles:
\t\theadset_head_unit: Headset Head Unit (HSP/HFP) (sinks: 1, sources: 1, priority: 30, available: yes)
\t\ta2dp_sink: High Fidelity Playback (A2DP Sink) (sinks: 1, sources: 0, priority: 40, available: yes)
\t\toff: Off (sinks: 0, sources: 0, priority: 0, available: yes)
\tActive Profile: a2dp_sink
"""


class PulseAudioCoordinatorTests(unittest.TestCase):
    def test_parse_sources_filters_monitors_and_internal_by_default(self):
        eps = parse_pulse_endpoints(_SAMPLE_SOURCES, "source", include_internal=False)
        self.assertEqual(len(eps), 2)
        self.assertEqual(eps[0].transport, "usb")
        self.assertEqual(eps[0].device_id, "usb:alsa_input.usb-Anker_PowerConf_S3-00.mono-fallback")
        self.assertTrue(eps[0].muted)
        self.assertEqual(eps[1].transport, "bluetooth")
        self.assertEqual(eps[1].device_id, "bt:AA:BB:CC:DD:EE:FF")
        self.assertEqual(eps[1].bluetooth_mac, "AA:BB:CC:DD:EE:FF")

        with_internal = parse_pulse_endpoints(_SAMPLE_SOURCES, "source", include_internal=True)
        self.assertEqual(len(with_internal), 3)

    def test_parse_cards_and_profile_selection(self):
        cards = parse_pulse_cards(_SAMPLE_CARDS)
        self.assertEqual(len(cards), 1)
        card = cards[0]
        self.assertEqual(card.bluetooth_mac, "AA:BB:CC:DD:EE:FF")
        self.assertEqual(card.active_profile, "a2dp_sink")
        self.assertEqual(select_bluetooth_profile(card, need_mic=False), "a2dp_sink")
        self.assertEqual(select_bluetooth_profile(card, need_mic=True), "headset_head_unit")

    def test_combo_bluetooth_device_switches_a2dp_to_hfp_and_rebinds_speaker(self):
        mac = "AA:BB:CC:DD:EE:FF"

        class _FakePulse:
            def __init__(self):
                self.active_profile = "a2dp_sink"
                self.profile_changes = []

            def has_bluetooth_module(self):
                return True

            def list_cards(self):
                return [
                    PulseCard(
                        card_id=5,
                        name="bluez_card.AA_BB_CC_DD_EE_FF",
                        active_profile=self.active_profile,
                        bluetooth_mac=mac,
                        profiles={
                            "a2dp_sink": PulseProfile("a2dp_sink", "A2DP", 1, 0, True),
                            "headset_head_unit": PulseProfile("headset_head_unit", "HFP", 1, 1, True),
                            "off": PulseProfile("off", "Off", 0, 0, True),
                        },
                    )
                ]

            def set_card_profile(self, card_name, profile):
                self.profile_changes.append((card_name, profile))
                self.active_profile = profile

            def list_sources(self):
                if self.active_profile == "headset_head_unit":
                    return [
                        PulseEndpoint(
                            kind="source",
                            pulse_name="bluez_source.AA_BB_CC_DD_EE_FF.headset_head_unit",
                            pulse_id=10,
                            display_name="Combo Headset",
                            transport="bluetooth",
                            bluetooth_mac=mac,
                        )
                    ]
                return []

            def list_sinks(self):
                return [
                    PulseEndpoint(
                        kind="sink",
                        pulse_name=f"bluez_sink.AA_BB_CC_DD_EE_FF.{self.active_profile}",
                        pulse_id=20 if self.active_profile == "a2dp_sink" else 21,
                        display_name="Combo Headset",
                        transport="bluetooth",
                        bluetooth_mac=mac,
                    )
                ]

        class _FakeBtBackend:
            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                return [
                    BluetoothAudioDevice(
                        address=mac,
                        name="Combo Headset",
                        paired=True,
                        trusted=True,
                        connected=True,
                        supports_mic=True,
                        supports_speaker=True,
                        kind="headset",
                    )
                ]

            def pair_and_connect(self, target, **kwargs):
                return self.list_devices()[0]

        pulse = _FakePulse()
        bt = BluetoothAudioManager({}, backend=_FakeBtBackend())
        coord = AudioCoordinator({}, pulse=pulse, bluetooth=bt)

        # 1. Speaker acquires first -> stays on A2DP sink.
        rebound = []
        sink_ep = coord.acquire_speaker(f"bt:{mac}", "spk1", rebind_cb=lambda ep: rebound.append(ep.pulse_name))
        self.assertEqual(sink_ep.pulse_name, "bluez_sink.AA_BB_CC_DD_EE_FF.a2dp_sink")
        self.assertEqual(pulse.profile_changes, [])

        # 2. Mic acquires SAME Bluetooth device -> switches card to HFP and rebinds speaker!
        mic_ep = coord.acquire_mic(f"bt:{mac}", "mic1")
        self.assertEqual(mic_ep.pulse_name, "bluez_source.AA_BB_CC_DD_EE_FF.headset_head_unit")
        self.assertEqual(pulse.active_profile, "headset_head_unit")
        self.assertEqual(rebound, ["bluez_sink.AA_BB_CC_DD_EE_FF.headset_head_unit"])

        # 3. Speaker releases while mic is still active -> MUST keep HFP profile!
        coord.release_speaker(f"bt:{mac}", "spk1")
        self.assertEqual(pulse.active_profile, "headset_head_unit")

        # 4. Another speaker joins while mic is active -> MUST stay on HFP, not switch to A2DP!
        sink_ep2 = coord.acquire_speaker(f"bt:{mac}", "spk2")
        self.assertEqual(sink_ep2.pulse_name, "bluez_sink.AA_BB_CC_DD_EE_FF.headset_head_unit")
        self.assertEqual(pulse.active_profile, "headset_head_unit")

        # 5. Mic releases while speaker spk2 is still active -> keep HFP until speaker stops.
        coord.release_mic(f"bt:{mac}", "mic1")
        self.assertEqual(pulse.active_profile, "headset_head_unit")

        # 6. Last lease releases -> restores original A2DP profile.
        coord.release_speaker(f"bt:{mac}", "spk2")
        self.assertEqual(pulse.active_profile, "a2dp_sink")

    def test_blocks_bluetooth_when_host_prerequisites_missing(self):
        class _NoBtPulse:
            def has_bluetooth_module(self):
                return False

            def list_sources(self):
                return []

            def list_sinks(self):
                return []

        class _DisabledBtBackend:
            def check_readiness(self):
                return BluetoothReadiness(
                    available=False,
                    adapter_found=True,
                    adapter_powered=True,
                    bluetoothd_audio_enabled=False,
                    error="宿主机 bluetoothd 禁用了音频插件",
                )

            def list_devices(self):
                return []

        coord = AudioCoordinator({}, pulse=_NoBtPulse(), bluetooth=BluetoothAudioManager({}, backend=_DisabledBtBackend()))
        with self.assertRaises(RuntimeError) as ctx:
            coord.acquire_mic("bt:AA:BB:CC:DD:EE:FF", "mic1")
        self.assertIn("bluetoothd", str(ctx.exception))
        self.assertIn("pulseaudio-module-bluetooth", str(ctx.exception))

    def test_auto_enable_host_bluetooth_audio_skips_when_ready_and_runs_nsenter_when_missing(self):
        from types import SimpleNamespace

        state = {"pa_bt": False, "bt_audio": False}
        invocations = []

        class _Pulse:
            _uid = 1000

            def has_bluetooth_module(self):
                return state["pa_bt"]

            def list_sources(self):
                return []

            def list_sinks(self):
                return []

        class _BtBackend:
            def check_readiness(self):
                return BluetoothReadiness(
                    available=state["bt_audio"],
                    adapter_found=True,
                    adapter_powered=True,
                    bluetoothd_audio_enabled=state["bt_audio"],
                    error="" if state["bt_audio"] else "disabled",
                )

            def list_devices(self):
                return []

            def scan_devices(self, *, scan_timeout_s=5.0):
                return []

        def _fake_runner(cmd, **kwargs):
            invocations.append((cmd, kwargs.get("input", "")))
            state["pa_bt"] = True
            state["bt_audio"] = True
            return SimpleNamespace(returncode=0, stdout="ok", stderr="")

        coord = AudioCoordinator({}, pulse=_Pulse(), bluetooth=BluetoothAudioManager({}, backend=_BtBackend()))
        res1 = coord.auto_enable_host_bluetooth_audio(runner=_fake_runner)
        self.assertEqual(res1["status"], "enabled")
        self.assertEqual(len(invocations), 1)
        self.assertEqual(invocations[0][0][:4], ["nsenter", "-t", "1", "-m"])
        self.assertEqual(invocations[0][0][-1], "1000")
        self.assertIn("pulseaudio-module-bluetooth", invocations[0][1])

        # Second call is a fast no-op because host is already ready.
        res2 = coord.auto_enable_host_bluetooth_audio(runner=_fake_runner)
        self.assertEqual(res2["status"], "already_ready")
        self.assertEqual(len(invocations), 1)

    def test_bluetooth_acquire_wait_does_not_block_other_device_release(self):
        import threading

        mac_a = "AA:BB:CC:DD:EE:01"
        mac_b = "AA:BB:CC:DD:EE:02"
        waiting_a = threading.Event()
        release_a = threading.Event()

        class _SlowPulse:
            def has_bluetooth_module(self):
                return True

            def list_cards(self):
                if not release_a.is_set():
                    waiting_a.set()
                    release_a.wait(timeout=3.0)
                return [
                    PulseCard(
                        card_id=1,
                        name=f"bluez_card.{mac_a.replace(':', '_')}",
                        active_profile="a2dp_sink",
                        bluetooth_mac=mac_a,
                        profiles={"a2dp_sink": PulseProfile("a2dp_sink", "A2DP", 1, 0, True)},
                    ),
                    PulseCard(
                        card_id=2,
                        name=f"bluez_card.{mac_b.replace(':', '_')}",
                        active_profile="a2dp_sink",
                        bluetooth_mac=mac_b,
                        profiles={"a2dp_sink": PulseProfile("a2dp_sink", "A2DP", 1, 0, True)},
                    ),
                ]

            def list_sinks(self):
                return [
                    PulseEndpoint("sink", f"bluez_sink.{mac_a.replace(':', '_')}.a2dp_sink", 1, "A", "bluetooth", bluetooth_mac=mac_a),
                    PulseEndpoint("sink", f"bluez_sink.{mac_b.replace(':', '_')}.a2dp_sink", 2, "B", "bluetooth", bluetooth_mac=mac_b),
                ]

            def list_sources(self):
                return []

            def set_card_profile(self, card_name, profile):
                pass

        class _Bt:
            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                return [
                    BluetoothAudioDevice(address=mac_a, name="A", paired=True, connected=True, supports_speaker=True),
                    BluetoothAudioDevice(address=mac_b, name="B", paired=True, connected=True, supports_speaker=True),
                ]

            def pair_and_connect(self, target, **kwargs):
                return BluetoothAudioDevice(address=target, name="Dev", paired=True, connected=True, supports_speaker=True)

        coord = AudioCoordinator({}, pulse=_SlowPulse(), bluetooth=BluetoothAudioManager({}, backend=_Bt()))
        # Pre-seed an active lease on device B (no profile restore needed on release).
        coord._bt_speaker_leases[mac_b] = {"spk_b"}

        worker = threading.Thread(target=lambda: coord.acquire_speaker(f"bt:{mac_a}", "spk_a"), daemon=True)
        worker.start()
        self.assertTrue(waiting_a.wait(timeout=2.0))
        try:
            done = threading.Event()
            releaser = threading.Thread(
                target=lambda: (coord.release_speaker(f"bt:{mac_b}", "spk_b"), done.set()),
                daemon=True,
            )
            releaser.start()
            # Must NOT block behind device A's slow pactl wait!
            self.assertTrue(done.wait(timeout=0.5))
        finally:
            release_a.set()
            worker.join(timeout=2.0)

    def test_concurrent_pair_on_same_mac_is_serialized_and_runs_once(self):
        import threading

        mac = "AA:BB:CC:DD:EE:99"
        entered = threading.Event()
        release = threading.Event()
        state = {"paired": False, "connected": False, "pair_calls": 0}

        class _Pulse:
            def has_bluetooth_module(self):
                return True

            def list_cards(self):
                return []

            def list_sources(self):
                return []

            def list_sinks(self):
                return []

        class _Bt:
            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                if not state["paired"]:
                    return []
                return [
                    BluetoothAudioDevice(
                        address=mac,
                        name="Combo",
                        paired=state["paired"],
                        trusted=state["paired"],
                        connected=state["connected"],
                        supports_mic=True,
                        supports_speaker=True,
                    )
                ]

            def pair_and_connect(self, target, **kwargs):
                state["pair_calls"] += 1
                entered.set()
                release.wait(timeout=2.0)
                state["paired"] = True
                state["connected"] = True
                return self.list_devices()[0]

        coord = AudioCoordinator({}, pulse=_Pulse(), bluetooth=BluetoothAudioManager({}, backend=_Bt()))
        results = []
        t1 = threading.Thread(target=lambda: results.append(coord._ensure_bt_connected_serialized(mac)), daemon=True)
        t2 = threading.Thread(target=lambda: results.append(coord._ensure_bt_connected_serialized(mac)), daemon=True)
        t1.start()
        self.assertTrue(entered.wait(timeout=1.0))
        t2.start()
        release.set()
        t1.join(timeout=2.0)
        t2.join(timeout=2.0)
        self.assertEqual(len(results), 2)
        self.assertEqual(state["pair_calls"], 1)


if __name__ == "__main__":
    unittest.main()
