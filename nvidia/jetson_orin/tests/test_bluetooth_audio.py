"""Tests for BlueZ audio device filtering, classification, and readiness checks."""

from __future__ import annotations

import unittest

from nvidia.jetson_orin.bluetooth_audio import (
    BluetoothAudioDevice,
    BluetoothAudioManager,
    BluetoothReadiness,
    DbusBluezBackend,
    UUID_AUDIO_SINK,
    UUID_HANDSFREE,
    classify_bt_device,
    evaluate_adapter_readiness,
    mac_to_pulse_suffix,
    normalize_mac,
)


class BluetoothAudioTests(unittest.TestCase):
    def test_mac_normalization(self):
        self.assertEqual(normalize_mac("aa-bb-cc-dd-ee-ff"), "AA:BB:CC:DD:EE:FF")
        self.assertEqual(normalize_mac("aa_bb_cc_dd_ee_ff"), "AA:BB:CC:DD:EE:FF")
        self.assertEqual(mac_to_pulse_suffix("aa:bb:cc:dd:ee:ff"), "AA_BB_CC_DD_EE_FF")
        with self.assertRaises(ValueError):
            normalize_mac("not-a-mac")

    def test_filters_non_audio_devices_and_unnamed_beacons(self):
        # Phone (Major Class 0x02) with Audio service bit must still be rejected.
        phone = {
            "Address": "11:22:33:44:55:66",
            "Name": "iPhone",
            "Class": 0x5A020C,
            "UUIDs": [f"{UUID_AUDIO_SINK}-0000-1000-8000-00805f9b34fb"],
        }
        self.assertIsNone(classify_bt_device(phone))

        # Laptop (Major Class 0x01)
        laptop = {"Address": "11:22:33:44:55:67", "Name": "MacBook", "Class": 0x1C010C}
        self.assertIsNone(classify_bt_device(laptop))

        # Bluetooth keyboard (Major Class 0x05)
        kbd = {"Address": "11:22:33:44:55:68", "Name": "BT Keyboard", "Class": 0x002540}
        self.assertIsNone(classify_bt_device(kbd))

        # Unnamed BLE beacon (Alias == MAC, unpaired)
        beacon = {
            "Address": "AA:BB:CC:DD:EE:01",
            "Alias": "AA-BB-CC-DD-EE-01",
            "Paired": False,
            "Connected": False,
            "Class": 0x240404,
        }
        self.assertIsNone(classify_bt_device(beacon))

    def test_classifies_headset_mic_speaker_and_headphones(self):
        # Combo headset (CoD 0x240404: Audio/Rendering + Audio/Video Wearable Headset)
        headset = classify_bt_device(
            {
                "Address": "AA:BB:CC:DD:EE:10",
                "Name": "Anker PowerConf",
                "Class": 0x240404,
                "RSSI": -52,
                "Paired": False,
                "Connected": False,
            }
        )
        self.assertIsNotNone(headset)
        self.assertTrue(headset.supports_mic)
        self.assertTrue(headset.supports_speaker)
        self.assertTrue(headset.matches_role("mic"))
        self.assertTrue(headset.matches_role("speaker"))
        self.assertIn("未配对", headset.display_title())
        self.assertIn("耳麦", headset.display_title())

        # Speaker-only paired device (A2DP Sink only, Loudspeaker CoD 0x240414)
        speaker = classify_bt_device(
            {
                "Address": "AA:BB:CC:DD:EE:11",
                "Name": "JBL Flip 6",
                "Class": 0x240414,
                "Paired": True,
                "Connected": True,
                "UUIDs": [f"{UUID_AUDIO_SINK}-0000-1000-8000-00805f9b34fb"],
            }
        )
        self.assertIsNotNone(speaker)
        self.assertTrue(speaker.matches_role("speaker"))
        self.assertFalse(speaker.matches_role("mic"))
        self.assertIn("已连接", speaker.display_title())

        # Unpaired headphones before SDP: may_have_mic allows selecting in ext_mic
        headphones_unpaired = classify_bt_device(
            {
                "Address": "AA:BB:CC:DD:EE:12",
                "Name": "Sony WH-1000XM5",
                "Class": 0x240418,
                "Paired": False,
            }
        )
        self.assertIsNotNone(headphones_unpaired)
        self.assertTrue(headphones_unpaired.matches_role("speaker"))
        self.assertTrue(headphones_unpaired.matches_role("mic"))

        # Once paired with HFP UUID, explicitly supports mic and speaker
        headphones_paired = classify_bt_device(
            {
                "Address": "AA:BB:CC:DD:EE:12",
                "Name": "Sony WH-1000XM5",
                "Class": 0x240418,
                "Paired": True,
                "UUIDs": [
                    f"{UUID_AUDIO_SINK}-0000-1000-8000-00805f9b34fb",
                    f"{UUID_HANDSFREE}-0000-1000-8000-00805f9b34fb",
                ],
            }
        )
        self.assertIsNotNone(headphones_paired)
        self.assertTrue(headphones_paired.supports_mic)
        self.assertTrue(headphones_paired.supports_speaker)

    def test_detects_jetpack6_disabled_bluetoothd_audio_plugins(self):
        # Exact UUID set seen on stock JetPack 6 (`--noplugin=audio,a2dp,avrcp`).
        stock_jetpack_adapter = {
            "Address": "DC:4A:9E:31:A4:1B",
            "Powered": True,
            "UUIDs": [
                "00001801-0000-1000-8000-00805f9b34fb",
                "00001800-0000-1000-8000-00805f9b34fb",
                "00001200-0000-1000-8000-00805f9b34fb",
                "0000180a-0000-1000-8000-00805f9b34fb",
            ],
        }
        readiness = evaluate_adapter_readiness(stock_jetpack_adapter)
        self.assertFalse(readiness.available)
        self.assertTrue(readiness.adapter_found)
        self.assertFalse(readiness.bluetoothd_audio_enabled)
        self.assertIn("enable_bluetooth_audio.sh", readiness.error)

        # Even if PulseAudio registers HFP/HSP (1108/111f), missing A2DP (110a)
        # still indicates bluetoothd --noplugin=audio,a2dp,avrcp is active.
        hfp_only_adapter = {
            **stock_jetpack_adapter,
            "UUIDs": [
                *stock_jetpack_adapter["UUIDs"],
                "00001108-0000-1000-8000-00805f9b34fb",
                "0000111f-0000-1000-8000-00805f9b34fb",
            ],
        }
        self.assertFalse(evaluate_adapter_readiness(hfp_only_adapter).available)

        enabled_adapter = {
            **stock_jetpack_adapter,
            "UUIDs": [
                *stock_jetpack_adapter["UUIDs"],
                "0000110a-0000-1000-8000-00805f9b34fb",
                "0000111f-0000-1000-8000-00805f9b34fb",
            ],
        }
        ok = evaluate_adapter_readiness(enabled_adapter)
        self.assertTrue(ok.available)
        self.assertTrue(ok.bluetoothd_audio_enabled)

    def test_manager_caches_and_filters_by_role(self):
        class _FakeBackend:
            def __init__(self):
                self.scan_calls = 0
                self.pair_calls = []

            def check_readiness(self):
                return BluetoothReadiness(available=True, adapter_found=True, adapter_powered=True, bluetoothd_audio_enabled=True)

            def list_devices(self):
                return [
                    BluetoothAudioDevice(address="AA:BB:CC:DD:EE:01", name="MicOnly", paired=True, supports_mic=True, supports_speaker=False, kind="mic"),
                    BluetoothAudioDevice(address="AA:BB:CC:DD:EE:02", name="SpkOnly", paired=True, supports_mic=False, supports_speaker=True, kind="speaker"),
                ]

            def scan_devices(self, *, scan_timeout_s=5.0):
                self.scan_calls += 1
                return [
                    *self.list_devices(),
                    BluetoothAudioDevice(address="AA:BB:CC:DD:EE:03", name="ComboBT", paired=False, supports_mic=True, supports_speaker=True, kind="headset"),
                ]

            def pair_and_connect(self, mac, **kwargs):
                self.pair_calls.append(mac)
                return BluetoothAudioDevice(address=mac, name="ComboBT", paired=True, trusted=True, connected=True, supports_mic=True, supports_speaker=True, kind="headset")

        backend = _FakeBackend()
        mgr = BluetoothAudioManager({"scan_timeout_s": 2.0}, backend=backend)
        mics, err = mgr.list_devices(role="mic", scan=False)
        self.assertEqual(err, "")
        self.assertEqual([d.name for d in mics], ["MicOnly"])

        mics_scanned, _ = mgr.list_devices(role="mic", scan=True)
        self.assertEqual(backend.scan_calls, 1)
        self.assertEqual([d.name for d in mics_scanned], ["MicOnly", "ComboBT"])

        paired = mgr.ensure_paired_and_connected("aa:bb:cc:dd:ee:03")
        self.assertTrue(paired.paired and paired.connected)
        self.assertEqual(backend.pair_calls, ["AA:BB:CC:DD:EE:03"])

    def test_dbus_backend_scan_does_not_hold_lock_across_inquiry_wait(self):
        import threading
        import time

        backend = DbusBluezBackend()
        started = threading.Event()

        def _fake_start():
            started.set()
            return "/org/bluez/hci0", True

        def _fake_stop(adapter_path, was_started):
            return []

        backend._start_discovery_rpc = _fake_start
        backend._stop_discovery_and_collect_rpc = _fake_stop

        t = threading.Thread(target=lambda: backend.scan_devices(scan_timeout_s=3.0), daemon=True)
        t.start()
        self.assertTrue(started.wait(timeout=1.0))
        try:
            # Acquiring backend._lock while scan_devices is sleeping must succeed immediately.
            t0 = time.monotonic()
            acquired = backend._lock.acquire(timeout=0.3)
            elapsed = time.monotonic() - t0
            self.assertTrue(acquired)
            backend._lock.release()
            self.assertLess(elapsed, 0.3)
        finally:
            backend._scan_interrupt.set()
            t.join(timeout=1.5)


if __name__ == "__main__":
    unittest.main()
