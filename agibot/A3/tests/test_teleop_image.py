"""Numerical image smoke-check and packaging contracts; no Docker required."""
import ast
import csv
import json
from pathlib import Path
import sys
import sysconfig
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_selfcheck import check
from agibot.A3.image.numerical_runtime import assemble, checksum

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
        before_check = dockerfile[:dockerfile.index("python3 -m agibot.A3.teleop_selfcheck --image")]
        copied = {name for line in before_check.splitlines() if line.startswith("COPY ")
                  and line.split()[-1] == "/work/agibot/A3/" for name in line.split()[1:-1]}
        self.assertIn("teleop_selfcheck.py", copied)
        self.assertIn("teleop_bridge.py", copied)
        self.assertIn("COPY resource/ /work/agibot/A3/resource/", before_check)
        self.assertIn("--only-binary=:all:", dockerfile)
        self.assertIn("python3 -m pip check", dockerfile)
        self.assertNotIn("COPY tests/", dockerfile)

    def test_image_installs_only_the_staged_numerical_runtime(self):
        dockerfile = (A3 / "Dockerfile").read_text()
        self.assertRegex(dockerfile.splitlines()[0], r"ros-base@sha256:[0-9a-f]{64}$")
        build, driver = dockerfile.split("FROM ros-base AS driver")
        self.assertIn("--root=/wheels --ignore-installed", build)
        self.assertIn("COPY --from=numerical /runtime/ /", driver)
        self.assertNotIn("/wheels", driver)
        self.assertNotIn("strip --", driver)
        self.assertNotIn("hardlink --", driver)

    def test_numerical_runtime_is_a_separate_consistent_copy(self):
        def fake_strip(command, check):
            self.assertTrue(check)
            self.assertEqual(command[-3], "-o")
            command[-2].write_bytes(command[-1].read_bytes()[:3])

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder).resolve() / "wheels"
            site = Path(sysconfig.get_path("purelib")).relative_to("/")
            record = "example.dist-info/RECORD"
            libs = ("cmeel.prefix/lib/example.so", "cmeel.prefix/lib/example.so.1")
            dev = "cmeel.prefix/include/example.h"
            files = {libs[0]: b"abcdebug", libs[1]: b"abcdebug", dev: b"header"}
            for name, data in files.items():
                source = root / site / name
                source.parent.mkdir(parents=True, exist_ok=True)
                source.write_bytes(data)
            manifest = root / site / record
            manifest.parent.mkdir()
            manifest.write_text("".join(f"{n},{checksum(d)},{len(d)}\n" for n, d in files.items())
                                + f"{record},,\n")
            original = manifest.read_bytes()
            for strip, expected in ((None, b"abcdebug"), ("strip", b"abc")):
                output = root.parent / str(strip)
                with self.subTest(strip=strip), patch("shutil.which", return_value=strip), \
                        patch("subprocess.run", side_effect=fake_strip):
                    assemble(root, output)
                    copy = output / site
                    self.assertFalse((copy / dev).exists())
                    self.assertTrue((copy / libs[0]).samefile(copy / libs[1]))
                    self.assertFalse((copy / libs[0]).samefile(root / site / libs[0]))
                    self.assertEqual((copy / libs[0]).read_bytes(), expected)
                    with (copy / record).open(newline="") as stream:
                        entries = list(csv.reader(stream))
                    self.assertEqual(entries, [[n, checksum(expected), str(len(expected))] for n in libs]
                                     + [[record, "", ""]])
            self.assertEqual(manifest.read_bytes(), original)
            self.assertEqual({n: (root / site / n).read_bytes() for n in files}, files)
            (root / site / libs[0]).write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "unexpected installed wheel"):
                assemble(root, root.parent / "invalid")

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
        self.assertNotIn("COPY teleop_*.py", source)
        for name in ("teleop_behavior.py", "teleop_probe.py", "teleop_evidence.py", "engineering/"):
            self.assertNotIn(name, source)
        self.assertIn("main.py", source)

    def test_runtime_copies_all_relative_teleop_dependencies(self):
        source = (A3/"Dockerfile").read_text()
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
