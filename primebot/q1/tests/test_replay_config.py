"""Exercise persistent Q1 replay output selection without ROS or hardware."""
import io
from pathlib import Path
import stat
import sys
import unittest
from unittest.mock import patch

import yaml

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
import replay_config


class ReplayOutputConfig(unittest.TestCase):
    def test_standard_image_and_mount(self):
        service = yaml.safe_load((Q1 / "deploy/service.yml").read_text(encoding="utf-8"))["primebot-q1"]
        self.assertIn(f"/opt/phanthy-motus/data/q1_settings:{replay_config.OUTPUT_FLAG.parent.as_posix()}:ro",
                      service["volumes"])
        self.assertIn("COPY replay_config.py ", (Q1 / "Dockerfile").read_text(encoding="utf-8"))
        self.assertEqual(replay_config.OUTPUT_FLAG.name, "upper_replay_enabled")
        self.assertIs(yaml.safe_load((Q1 / "config.yaml").read_text(encoding="utf-8"))["upper_replay_enabled"], False)

    @patch("replay_config.OUTPUT_FLAG")
    def test_absent_flag_preserves_explicit_yaml_only(self, flag):
        flag.lstat.side_effect = FileNotFoundError
        for value in (True, False, "true", 1, None):
            with self.subTest(value=value):
                self.assertIs(replay_config.replay_output_enabled({"upper_replay_enabled": value}), value is True)

    @patch("replay_config.OUTPUT_FLAG")
    def test_operator_choice_survives_fresh_config_and_can_be_reversed(self, flag):
        flag.lstat.return_value.st_mode = stat.S_IFREG
        flag.open.side_effect = [io.BytesIO(payload) for payload in (b"true\n", b"true\n", b"false\n")]
        for yaml_value, expected in [(False, True), (False, True), (True, False)]:
            self.assertIs(replay_config.replay_output_enabled({"upper_replay_enabled": yaml_value}), expected)

    @patch("replay_config.OUTPUT_FLAG")
    def test_invalid_or_unreadable_flag_overrides_even_enabled_yaml(self, flag):
        enabled = {"upper_replay_enabled": True}
        with self.assertLogs(level="WARNING"):
            for mode in (stat.S_IFDIR, stat.S_IFLNK, stat.S_IFIFO):
                flag.lstat.return_value.st_mode = mode
                self.assertFalse(replay_config.replay_output_enabled(enabled))
            flag.open.assert_not_called()
            flag.lstat.return_value.st_mode = stat.S_IFREG
            for payload in (b"", b"1", b"True", b"true\nfalse", b"true" + b" " * 20, b"\xff"):
                flag.open.return_value = io.BytesIO(payload)
                self.assertFalse(replay_config.replay_output_enabled(enabled))
            flag.open.side_effect = PermissionError
            self.assertFalse(replay_config.replay_output_enabled(enabled))
            flag.lstat.side_effect = PermissionError
            self.assertFalse(replay_config.replay_output_enabled(enabled))
