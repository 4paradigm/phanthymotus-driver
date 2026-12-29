"""The optional Pro configuration requires an explicit per-service selection."""
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml

from common.vendor_runtime import load_config

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
SERVICE = "deep-robotics-lynx-m20"


class AudioConfigurationTests(unittest.TestCase):
    def test_read_only_hikvision_directory(self):
        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())[SERVICE]
        mounts = [v for v in service["volumes"] if isinstance(v, dict)
                  and v["target"] == "/run/secrets/hikvision"]
        self.assertEqual(1, len(mounts))
        self.assertIs(mounts[0]["read_only"], True)
        self.assertEqual(f"/opt/phanthy-motus/drivers/{SERVICE}/hikvision", mounts[0]["source"])

    @patch.dict(os.environ, {}, clear=True)
    def test_only_explicit_driver_config_selects_audio_settings(self):
        entry = DRIVER / "main.py"
        image = load_config(entry)
        self.assertIs(image["audio"]["hikvision"]["exclusive"], False)
        with tempfile.TemporaryDirectory() as folder:
            approved = Path(folder) / "m20_hikvision_driver.yaml"
            os.environ["CONFIG_PATH"] = str(approved)
            with self.assertRaises(FileNotFoundError):
                load_config(entry)
            card = "microphone"
            self.assertIs(image[card]["enabled"], False)
            image[card]["enabled"] = True
            approved.write_text(yaml.safe_dump(image), encoding="utf-8")
            self.assertIs(load_config(entry)[card]["enabled"], True)
