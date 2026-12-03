"""Contract tests for the microphone card's ALSA/ffmpeg helpers.

The ROS-facing plugin needs rclpy, audio_msgs and a real sound card; device
discovery and the capture command do not, so they are tested here.
"""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parent))

import adam_mic_alsa as alsa


ARECORD_DJI = """\
**** List of CAPTURE Hardware Devices ****
card 0: PCH [HDA Intel PCH], device 0: ALC269VB Analog [ALC269VB Analog]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
card 3: DJI [DJI Mic Mini 2], device 0: USB Audio [USB Audio]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
"""

PROC_CARDS_DJI = """\
 0 [PCH            ]: HDA-Intel - HDA Intel PCH
                      HDA Intel PCH at 0x603d1a8000 irq 207
 3 [DJI            ]: USB-Audio - DJI Mic Mini 2
                      DJI Mic Mini 2 at usb-3610000.xhci-2.1, full speed
"""


def _completed(stdout):
    return subprocess.CompletedProcess(args=["arecord", "-l"], returncode=0,
                                       stdout=stdout, stderr="")


class DetectDeviceTests(unittest.TestCase):
    def setUp(self):
        self.proc = tempfile.NamedTemporaryFile("w", suffix=".cards",
                                                delete=False, encoding="utf-8")
        self.proc.write(PROC_CARDS_DJI)
        self.proc.close()
        self.proc_path = self.proc.name

    def tearDown(self):
        Path(self.proc_path).unlink(missing_ok=True)

    def test_finds_dji_receiver_by_name(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertEqual(alsa.detect_capture_device("dji"),
                             "plughw:CARD=DJI,DEV=0")

    def test_match_is_case_insensitive(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertEqual(alsa.detect_capture_device("DjI"),
                             "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_no_card_matches(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed(ARECORD_DJI)):
            self.assertIsNone(alsa.detect_capture_device(
                "respeaker", proc_cards=self.proc_path))

    def test_falls_back_to_proc_when_arecord_is_missing(self):
        """The image ships ffmpeg but not alsa-utils, so this is the normal path."""
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertEqual(
                alsa.detect_capture_device("dji", proc_cards=self.proc_path),
                "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_proc_has_no_match(self):
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertIsNone(alsa.detect_capture_device(
                "respeaker", proc_cards=self.proc_path))

    def test_returns_none_when_proc_cards_is_missing(self):
        with mock.patch.object(alsa.subprocess, "run",
                               side_effect=FileNotFoundError("arecord")):
            self.assertIsNone(alsa.detect_capture_device(
                "dji", proc_cards=str(Path(self.proc_path) / "missing")))

    def test_empty_arecord_output_falls_back_to_proc(self):
        with mock.patch.object(alsa.subprocess, "run",
                               return_value=_completed("")):
            self.assertEqual(
                alsa.detect_capture_device("dji", proc_cards=self.proc_path),
                "plughw:CARD=DJI,DEV=0")

    def test_returns_none_when_no_source_matches(self):
        empty = tempfile.NamedTemporaryFile("w", suffix=".cards", delete=False,
                                            encoding="utf-8")
        empty.write("")
        empty.close()
        try:
            with mock.patch.object(alsa.subprocess, "run",
                                   return_value=_completed("")):
                self.assertIsNone(alsa.detect_capture_device(
                    "dji", proc_cards=empty.name))
        finally:
            Path(empty.name).unlink(missing_ok=True)


class CommandTests(unittest.TestCase):
    def test_stereo_48k_is_converted_to_mono_16k(self):
        command = alsa.build_ffmpeg_command("plughw:CARD=DJI,DEV=0")
        joined = " ".join(command)
        self.assertIn("-ar 48000", joined)
        self.assertIn("-ac 2", joined)
        self.assertIn("aresample=16000", joined)
        self.assertIn("pan=mono|c0=c0", joined)
        self.assertEqual(command[-3:], ["-f", "s16le", "pipe:1"])

    def test_channel_selection_is_configurable(self):
        command = alsa.build_ffmpeg_command(
            "plughw:CARD=DJI,DEV=0", channel=1)
        self.assertIn("pan=mono|c0=c1", " ".join(command))

    def test_mono_input_skips_the_pan_filter(self):
        command = alsa.build_ffmpeg_command(
            "plughw:CARD=DJI,DEV=0", input_channels=1)
        self.assertNotIn("pan=", " ".join(command))
        self.assertIn("aresample=16000", " ".join(command))

    def test_device_is_passed_through_verbatim(self):
        command = alsa.build_ffmpeg_command("hw:CARD=L16K6Ch,DEV=0")
        self.assertIn("hw:CARD=L16K6Ch,DEV=0", command)


if __name__ == "__main__":
    unittest.main()
