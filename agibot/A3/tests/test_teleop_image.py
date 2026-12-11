"""Numerical image smoke-check and packaging contracts; no Docker required."""
import ast
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_selfcheck import check

A3 = Path(__file__).resolve().parents[1]


class ImageTests(unittest.TestCase):
    def test_numerical_selfcheck_runs_child_and_reaps_it(self):
        result = check()
        self.assertEqual(result["selfcheck"], "passed")
        self.assertEqual(result["joint_count"], 14)
        self.assertTrue(result["child_reaped"])
        self.assertFalse(result["robot_connected"])
        self.assertFalse(result["output_active"])
        json.dumps(result, allow_nan=False)

    def test_image_mode_rejects_non_linux_before_ros_init(self):
        with patch("sys.platform", "darwin"), self.assertRaisesRegex(RuntimeError, "requires_linux_arm64"):
            check(image=True)

    def test_image_runs_selfcheck_after_modules_and_model_are_copied(self):
        dockerfile = (A3/"Dockerfile").read_text()
        self.assertLess(dockerfile.index("COPY teleop_bridge.py"), dockerfile.index("teleop_selfcheck --image"))
        self.assertLess(dockerfile.index("COPY resource/"), dockerfile.index("teleop_selfcheck --image"))
        self.assertIn("--only-binary=:all:", dockerfile)
        self.assertIn("python3 -m pip check", dockerfile)
        self.assertNotIn("COPY tests/", dockerfile)

    def test_numeric_dependencies_are_explicitly_versioned(self):
        lines = [line for line in (A3/"requirements-teleop.txt").read_text().splitlines()
                 if line and not line.startswith("#")]
        self.assertTrue(all("==" in line for line in lines))
        self.assertIn("numpy==2.2.6", lines)
        self.assertIn("pin==3.4.0", lines)
        self.assertFalse(any("casadi" in line for line in lines))

    def test_default_image_excludes_engineering_entry_points(self):
        source = (A3/"Dockerfile").read_text()
        runtime, rest = source.split("FROM runtime AS engineering", 1)
        engineering, production = rest.split("FROM runtime AS production", 1)
        self.assertNotIn("COPY teleop_*.py", runtime)
        for name in ("teleop_behavior.py", "teleop_probe.py", "teleop_evidence.py"):
            self.assertNotIn(name, runtime)
            self.assertIn(name, engineering)
            self.assertNotIn(name, production)
        self.assertIn("engineering/run_behavior.sh", engineering)
        self.assertIn("main.py", production)

    def test_runtime_copies_all_relative_teleop_dependencies(self):
        source = (A3/"Dockerfile").read_text().split("FROM runtime AS engineering", 1)[0]
        copied = {word for line in source.splitlines() if line.startswith("COPY ")
                  for word in line.split()[1:-1] if word.startswith("teleop_")}
        for filename in copied:
            tree = ast.parse((A3/filename).read_text())
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.level == 1 and node.module:
                    if node.module.startswith("teleop_"):
                        self.assertIn(node.module+".py", copied,
                                      f"{filename} imports omitted runtime module {node.module}")


if __name__ == "__main__":
    unittest.main()
