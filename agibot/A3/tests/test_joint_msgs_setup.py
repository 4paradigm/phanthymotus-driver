"""离线验证 joint_msgs 启动流程。临时 colcon 替身不依赖 ROS 或现场目录。"""

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "prepare_joint_msgs.sh"

COLCON = """#!/bin/bash
set -e
[[ "$*" == "build --base-paths src --packages-select joint_msgs "* ]]
echo build >> "$A3_JOINT_MSG_CACHE_ROOT/builds"
[[ -z "${FAIL_BUILD:-}" ]] || exit 1
mkdir -p install/python/joint_msgs/msg
touch install/python/joint_msgs/__init__.py
echo 'class JointCommand: pass' > install/python/joint_msgs/msg/__init__.py
printf 'export PYTHONPATH="%s/install/python"\\n' "$PWD" > install/local_setup.bash
"""


class JointMessagesSetupTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ws = self.root / "a3_joint_msgs_ws"
        self.setup = self.ws / "install/local_setup.bash"
        self.msg = self.root / "official package/share/joint_msgs/msg"
        self.msg.mkdir(parents=True)
        self.command = self.msg / "JointCommand.msg"
        self.command.write_text("std_msgs/Header header\njoint_msgs/Part[] parts\n")
        (self.msg / "Part.msg").write_text("float64 value\n")
        colcon = self.root / "colcon"
        colcon.write_text(COLCON)
        colcon.chmod(0o700)
        self.env = {
            "PATH": f"{self.root}:{Path(sys.executable).parent}:/usr/bin:/bin",
            "PYTHONDONTWRITEBYTECODE": "1",
            "A3_JOINT_MSG_DIR": str(self.msg),
            "A3_JOINT_MSG_CACHE_ROOT": str(self.root),
        }

    def prepare(self, success=True, **env):
        result = subprocess.run(["bash", SCRIPT], env={**self.env, **env}, cwd=self.root,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode == 0, success, result.stdout + result.stderr)
        if not success:
            self.assertIn("[warn]", result.stderr)
            self.assertFalse(self.setup.exists())
        return result.stderr

    def builds(self):
        path = self.root / "builds"
        return len(path.read_text().splitlines()) if path.exists() else 0

    def test_existing_native_package_needs_no_sources(self):
        self.command.unlink()
        native = self.root / "native/joint_msgs/msg"
        native.mkdir(parents=True)
        (native / "__init__.py").write_text("class JointCommand: pass\n")
        self.prepare(PYTHONPATH=str(self.root / "native"))
        self.assertFalse(self.ws.exists())
        self.assertEqual(self.builds(), 0)

    def test_only_message_definitions_are_copied_and_unchanged_cache_is_reused(self):
        (self.msg.parent / "CMakeLists.txt").write_text("message(FATAL_ERROR host_script)")
        (self.msg / "libjoint_msgs.so").write_text("host library")
        self.prepare()
        src = self.ws / "generated/src/joint_msgs"
        self.assertEqual({p.name for p in (src / "msg").iterdir()}, {"JointCommand.msg", "Part.msg"})
        self.assertEqual((src / "msg/JointCommand.msg").read_bytes(), self.command.read_bytes())
        self.assertIn("DEPENDENCIES std_msgs", (src / "CMakeLists.txt").read_text())
        subprocess.run(["bash", "-ec", 'source "$1"; python3 -c "from joint_msgs.msg import JointCommand"',
                        "verify", self.setup], check=True, cwd=self.root, env=self.env, timeout=5)
        self.prepare()
        self.assertEqual(self.builds(), 1)

    def test_changed_nested_type_invalidates_previously_sourced_cache(self):
        self.prepare()
        part = self.msg / "Part.msg"
        old = part.stat()
        part.write_text("float32 value\n")
        os.utime(part, ns=(old.st_atime_ns, old.st_mtime_ns))
        self.prepare(PYTHONPATH=str(self.ws / "generated/install/python"))
        self.assertEqual(self.builds(), 2)
        self.assertEqual((self.ws / "generated/src/joint_msgs/msg/Part.msg").read_bytes(), part.read_bytes())
        self.command.unlink()
        self.assertIn("JointCommand.msg", self.prepare(success=False))
        self.assertEqual(self.builds(), 2)

    def test_failed_rebuild_leaves_no_stale_setup_and_can_retry(self):
        self.prepare()
        self.command.write_text("std_msgs/Header header\n")
        self.prepare(success=False, FAIL_BUILD="1")
        self.prepare()
        self.assertEqual(self.builds(), 3)
        self.assertTrue(self.setup.is_file())

    def test_rejects_symlinked_source_without_running_colcon(self):
        (self.msg / "Alias.msg").symlink_to(self.command)
        self.prepare(success=False)
        self.assertEqual(self.builds(), 0)


if __name__ == "__main__":
    unittest.main()
