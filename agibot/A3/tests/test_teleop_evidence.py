"""Read-only allowlist extraction must not disclose adjacent secret settings."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.engineering.teleop_evidence import config_hints


class EvidenceTests(unittest.TestCase):
    def test_only_allowlisted_scalar_keys_are_collected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root/"teleop_avatar"
            config.mkdir()
            (config/"config.yaml").write_text(
                "deadman_timeout_ms: 300\npassword: dont-report\n"
                "hold_secret: dont-report\npreset: service\nother: value\n")
            result, skipped = config_hints([root])
        self.assertEqual(skipped, 0)
        self.assertEqual(result[0]["hints"], [
            {"line": 1, "key": "deadman_timeout_ms", "value": "300"},
            {"line": 4, "key": "preset", "value": "service"}])

    def test_symlink_files_not_read(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root/"mc"
            config.mkdir()
            (root/"private.yaml").write_text("timeout: 100")
            (config/"linked.yaml").symlink_to(root/"private.yaml")
            result, _ = config_hints([root])
        self.assertEqual(result, [])


if __name__ == "__main__":
    unittest.main()
