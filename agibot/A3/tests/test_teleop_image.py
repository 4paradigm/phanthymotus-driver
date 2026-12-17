"""Numerical image smoke-check and packaging contracts; no Docker required."""
import ast
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_selfcheck import check

A3 = Path(__file__).resolve().parents[1]


def runtime_files(dockerfile):
    return {path.name for line in dockerfile.splitlines() if line.startswith("COPY ")
            and line.split()[-1] == "/work/agibot/A3/"
            for pattern in line.split()[1:-1] for path in A3.glob(pattern) if path.is_file()}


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
        before_check = dockerfile[:dockerfile.index("python3 -m agibot.A3.teleop_selfcheck --image")]
        copied = runtime_files(before_check)
        self.assertIn("teleop_selfcheck.py", copied)
        self.assertIn("teleop_bridge.py", copied)
        self.assertIn("COPY resource/ /work/agibot/A3/resource/", before_check)
        self.assertIn("--only-binary=:all:", dockerfile)
        self.assertIn("python3 -m pip check", dockerfile)
        self.assertIn("test ! -e /usr/local/lib/python3.10/dist-packages/cmeel.prefix", before_check)
        self.assertIn("-links +1", before_check)
        self.assertNotIn("COPY tests/", dockerfile)

    def _run_trim(self, tools, *, failing=None, library=True):
        # Run the Dockerfile's actual /bin/sh chain on a disposable fake wheel.
        # Use echo/false for the optional tools and pip, even on noexec /tmp.
        text = (A3/"Dockerfile").read_text().replace("\\\n", " ")
        start = text.index("test -d cmeel.prefix/lib")
        end = text.index("python3 -m pip check", start) + len("python3 -m pip check")
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            if library:
                lib = root/"cmeel.prefix/lib"
                lib.mkdir(parents=True)
                (lib/"single.so.1").write_bytes(b"one library")
            (root/"find").symlink_to(shutil.which("find"))
            for name in (*tools, "python3"):
                (root/name).symlink_to(shutil.which("false" if name == failing else "echo"))
            return subprocess.run(["/bin/sh", "-c", text[start:end]], cwd=root, env={"PATH": folder},
                                  text=True, capture_output=True, timeout=5)

    def test_trim_can_skip_either_tool_and_accepts_no_duplicate_libraries(self):
        for tools in ((), ("strip",), ("hardlink",), ("strip", "hardlink")):
            with self.subTest(tools=tools):
                result = self._run_trim(tools)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("--strip-unneeded" if "strip" in tools else "strip unavailable", result.stdout)
                self.assertIn("--ignore-time" if "hardlink" in tools else "hardlink unavailable", result.stdout)
                if "hardlink" in tools:
                    self.assertIn("first hardlinked library: none", result.stdout)
                self.assertIn("-m pip check", result.stdout)

    def test_trim_preserves_failures_of_installed_tools_and_dependency_checks(self):
        for name in ("strip", "hardlink", "python3"):
            with self.subTest(failing=name):
                result = self._run_trim(("strip", "hardlink"), failing=name)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn("-m pip check", result.stdout)
        self.assertNotEqual(self._run_trim((), library=False).returncode, 0)

    def test_numeric_dependencies_are_explicitly_versioned(self):
        lines = [line for line in (A3/"requirements-teleop.txt").read_text().splitlines()
                 if line and not line.startswith("#")]
        self.assertTrue(all("==" in line and " --hash=sha256:" in line for line in lines))
        lines = [line.split(" --hash=")[0] for line in lines]
        self.assertIn("numpy==2.2.6", lines)
        self.assertIn("pin==3.4.0", lines)
        self.assertFalse(any("casadi" in line for line in lines))

    def test_default_image_excludes_engineering_entry_points(self):
        source = (A3/"Dockerfile").read_text()
        copied = runtime_files(source)
        for name in ("teleop_behavior.py", "teleop_probe.py", "teleop_evidence.py", "engineering/"):
            self.assertNotIn(name, source)
            self.assertNotIn(name, copied)
        self.assertIn("main.py", source)

    def test_runtime_copies_all_relative_teleop_dependencies(self):
        source = (A3/"Dockerfile").read_text()
        copied = {name for name in runtime_files(source) if name.startswith("teleop_")}
        self.assertEqual(copied, {path.name for path in A3.glob("teleop_*.py")})
        for filename in copied:
            tree = ast.parse((A3/filename).read_text())
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.level == 1 and node.module:
                    if node.module.startswith("teleop_"):
                        self.assertIn(node.module+".py", copied,
                                      f"{filename} imports omitted runtime module {node.module}")


if __name__ == "__main__":
    unittest.main()
