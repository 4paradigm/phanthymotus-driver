import importlib.util
import sys
import tempfile
from pathlib import Path
import unittest
from unittest.mock import Mock, patch


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / "deploy"
    / "localization"
    / "localization_mode_manager.py"
)
SPEC = importlib.util.spec_from_file_location(
    "panther_localization_mode_manager", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class LocalizationModeManagerTest(unittest.TestCase):
    def test_mapping_failure_restores_static_even_without_map_path(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            map_path = root_path / "missing" / "static_map.path"
            state_path = root_path / "state.json"
            calls = []

            def systemctl(*args):
                calls.append(args)
                if args == ("start", MODULE.MAPPING_UNIT):
                    raise RuntimeError("mapping failed")

            with patch.object(MODULE, "MAP_PATH_FILE", map_path), \
                    patch.object(MODULE, "STATE_FILE", state_path), \
                    patch.object(MODULE, "systemctl", side_effect=systemctl), \
                    patch.object(MODULE, "wait_active"), \
                    patch.object(
                        MODULE, "is_active",
                        side_effect=lambda unit: unit == MODULE.STATIC_UNIT):
                with self.assertRaisesRegex(RuntimeError, "previous mode restored"):
                    MODULE.switch_to_mapping()

            self.assertIn(("stop", MODULE.STATIC_UNIT), calls)
            self.assertIn(("stop", MODULE.MAPPING_UNIT), calls)
            self.assertIn(("restart", MODULE.STATIC_UNIT), calls)
            self.assertEqual(calls.count(("stop", MODULE.STATIC_UNIT)), 1)
            self.assertIn('"mode": "static"', state_path.read_text())

    def test_mapping_failure_restores_previous_static_mode(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            old_map = root_path / "old" / "old.yaml"
            old_map.parent.mkdir()
            old_map.write_text("image: old.pgm\n")
            map_path = root_path / "static_map.path"
            map_path.write_text(str(old_map) + "\n")
            state_path = root_path / "state.json"
            calls = []

            def systemctl(*args):
                calls.append(args)
                if args == ("start", MODULE.MAPPING_UNIT):
                    raise RuntimeError("mapping failed")

            with patch.object(MODULE, "MAP_PATH_FILE", map_path), \
                    patch.object(MODULE, "STATE_FILE", state_path), \
                    patch.object(MODULE, "systemctl", side_effect=systemctl), \
                    patch.object(MODULE, "wait_active"), \
                    patch.object(
                        MODULE, "is_active",
                        side_effect=lambda unit: unit == MODULE.STATIC_UNIT):
                with self.assertRaisesRegex(RuntimeError, "previous mode restored"):
                    MODULE.switch_to_mapping()

            self.assertIn(("stop", MODULE.STATIC_UNIT), calls)
            self.assertIn(("start", MODULE.MAPPING_UNIT), calls)
            self.assertIn(("stop", MODULE.MAPPING_UNIT), calls)
            self.assertIn(("restart", MODULE.STATIC_UNIT), calls)
            self.assertIn('"mode": "static"', state_path.read_text())
            self.assertIn('"map_name": "old"', state_path.read_text())

    def test_static_failure_restores_previous_static_map(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            old_map = root_path / "maps" / "old" / "old.yaml"
            new_map = root_path / "maps" / "new" / "new.yaml"
            old_map.parent.mkdir(parents=True)
            new_map.parent.mkdir(parents=True)
            old_map.write_text("image: old.pgm\n")
            new_map.write_text("image: new.pgm\n")
            map_path = root_path / "static_map.path"
            map_path.write_text(str(old_map) + "\n")
            state_path = root_path / "state.json"
            restart_failures = 1

            def systemctl(*args):
                nonlocal restart_failures
                if args == ("restart", MODULE.STATIC_UNIT) and restart_failures:
                    restart_failures -= 1
                    raise RuntimeError("static failed")

            with patch.object(MODULE, "MAPS_DIR", root_path / "maps"), \
                    patch.object(MODULE, "MAP_PATH_FILE", map_path), \
                    patch.object(MODULE, "STATE_FILE", state_path), \
                    patch.object(MODULE, "systemctl", side_effect=systemctl), \
                    patch.object(MODULE, "wait_active"), \
                    patch.object(
                        MODULE, "is_active",
                        side_effect=lambda unit: unit == MODULE.STATIC_UNIT):
                with self.assertRaisesRegex(RuntimeError, "previous mode restored"):
                    MODULE.switch_to_static("new")

            self.assertEqual(map_path.read_text().strip(), str(old_map))
            self.assertIn('"mode": "static"', state_path.read_text())
            self.assertIn('"map_name": "old"', state_path.read_text())

    def test_mapping_to_static_failure_restores_previous_map_path(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            old_map = root_path / "maps" / "old" / "old.yaml"
            new_map = root_path / "maps" / "new" / "new.yaml"
            old_map.parent.mkdir(parents=True)
            new_map.parent.mkdir(parents=True)
            old_map.write_text("image: old.pgm\n")
            new_map.write_text("image: new.pgm\n")
            map_path = root_path / "static_map.path"
            map_path.write_text(str(old_map) + "\n")
            state_path = root_path / "state.json"

            def systemctl(*args):
                if args == ("restart", MODULE.STATIC_UNIT):
                    raise RuntimeError("static failed")

            with patch.object(MODULE, "MAPS_DIR", root_path / "maps"), \
                    patch.object(MODULE, "MAP_PATH_FILE", map_path), \
                    patch.object(MODULE, "STATE_FILE", state_path), \
                    patch.object(MODULE, "systemctl", side_effect=systemctl), \
                    patch.object(MODULE, "wait_active"), \
                    patch.object(
                        MODULE, "is_active",
                        side_effect=lambda unit: unit == MODULE.MAPPING_UNIT):
                with self.assertRaisesRegex(RuntimeError, "previous mode restored"):
                    MODULE.switch_to_static("new")

            self.assertEqual(map_path.read_text().strip(), str(old_map))
            self.assertIn('"mode": "mapping"', state_path.read_text())

    def test_idle_static_failure_restores_previous_map_path(self):
        with tempfile.TemporaryDirectory() as root:
            root_path = Path(root)
            old_map = root_path / "maps" / "old" / "old.yaml"
            new_map = root_path / "maps" / "new" / "new.yaml"
            old_map.parent.mkdir(parents=True)
            new_map.parent.mkdir(parents=True)
            old_map.write_text("image: old.pgm\n")
            new_map.write_text("image: new.pgm\n")
            map_path = root_path / "static_map.path"
            map_path.write_text(str(old_map) + "\n")
            state_path = root_path / "state.json"

            def systemctl(*args):
                if args == ("restart", MODULE.STATIC_UNIT):
                    raise RuntimeError("static failed")

            with patch.object(MODULE, "MAPS_DIR", root_path / "maps"), \
                    patch.object(MODULE, "MAP_PATH_FILE", map_path), \
                    patch.object(MODULE, "STATE_FILE", state_path), \
                    patch.object(MODULE, "systemctl", side_effect=systemctl), \
                    patch.object(MODULE, "wait_active"), \
                    patch.object(MODULE, "is_active", return_value=False):
                with self.assertRaisesRegex(RuntimeError, "previous mode restored"):
                    MODULE.switch_to_static("new")

            self.assertEqual(map_path.read_text().strip(), str(old_map))
            self.assertIn('"mode": "idle"', state_path.read_text())

    def test_host_installer_requires_explicit_nav2_policy_and_disables_mapping_boot(self):
        deploy_dir = MODULE_PATH.parent
        installer = (deploy_dir / "install_host_localization.sh").read_text(
            encoding="utf-8")
        manager_unit = (
            deploy_dir / "panther-localization-mode-manager.service"
        ).read_text(encoding="utf-8")
        self.assertIn("--apply-nav2-policy", installer)
        self.assertIn("--skip-nav2-policy", installer)
        self.assertIn("--backup-dir", installer)
        self.assertIn("systemctl disable panther-mapping-slam.service", installer)
        self.assertNotIn("systemctl enable panther-mapping-slam.service", installer)
        self.assertIn("LOCALIZATION_STATE_FILE", installer)
        self.assertIn('{"mode":"static","map_name"', installer)
        self.assertIn("mktemp", installer)
        self.assertIn("Wants=panther-ekf.service", manager_unit)
        self.assertIn("After=network.target panther-ekf.service", manager_unit)


if __name__ == "__main__":
    unittest.main()
