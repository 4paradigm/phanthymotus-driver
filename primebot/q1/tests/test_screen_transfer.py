"""Offline Q1 transfer contracts. The optional OpenSSH test only uses local pipes."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
if str(Q1) not in sys.path:
    sys.path.insert(0, str(Q1))

import screen_transfer as transfer

CLIP = b"\x00\xff\x80test clip\n"
SERVER = os.environ.get("Q1_TEST_SFTP_SERVER")


class ScreenTransferTests(unittest.TestCase):
    def setUp(self):
        def replace(patcher):
            self.addCleanup(patcher.stop)
            return patcher.start()

        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.auth = Path(temporary.name)
        for name in ("id_ed25519", "known_hosts"):
            (self.auth / name).touch()
        replace(patch.object(transfer, "AUTH", self.auth))
        replace(patch.dict(os.environ, Q1_ROBOT_IP="192.0.2.1", Q1_SCREEN_SFTP_USER="screen",
                           Q1_SCREEN_SFTP_DIR="/incoming"))
        self.local_run = subprocess.run
        self.run = replace(patch("screen_transfer.subprocess.run"))
        self.run.return_value.stdout = b""
        self.service = transfer.ScreenTransfer()
        self.addCleanup(self.service.stop)
        self.deadline = time.monotonic() + 10

    def test_publish_verifies_bytes_before_rename_and_pins_host(self):
        def batch(command, **options):
            if options["cwd"]:
                folder = Path(options["cwd"])
                self.assertEqual((folder / "clip.mp4").read_bytes(), CLIP)
                (folder / "check.mp4").write_bytes(CLIP)
            return subprocess.CompletedProcess(command, 0, b"")

        self.run.side_effect = batch
        path = self.service.publish(CLIP, self.deadline)
        self.assertEqual(path, "/home/user/motus_screen/" + Path(path).name)
        self.assertTrue(transfer.MANAGED.fullmatch(Path(path).name))
        listing, upload, publish = self.run.call_args_list
        cmd = listing.args[0]
        self.assertEqual(cmd[-1], "screen@192.0.2.1")
        for option in ("-oStrictHostKeyChecking=yes", "-oIdentitiesOnly=yes", "-oIdentityAgent=none",
                       "-oBatchMode=yes", "-oGlobalKnownHostsFile=/dev/null",
                       f"-oUserKnownHostsFile={self.auth / 'known_hosts'}"):
            self.assertIn(option, cmd)
        self.assertEqual(listing.kwargs["input"], b"@cd /incoming\n@ls -ln\n")
        self.assertLessEqual(listing.kwargs["timeout"], 5)
        self.assertIn(b"@get ", upload.kwargs["input"])
        self.assertFalse(Path(upload.kwargs["cwd"]).exists())
        self.assertIn(f"@rename {Path(path).stem}.part {Path(path).name}\n".encode(), publish.kwargs["input"])

    def test_corrupt_readback_does_not_publish(self):
        def corrupt(cmd, **opts):
            if opts["cwd"]:
                (Path(opts["cwd"]) / "check.mp4").write_bytes(CLIP + b"x")
            return subprocess.CompletedProcess(cmd, 0, b"")

        self.run.side_effect = corrupt
        with self.assertRaisesRegex(RuntimeError, "校验"):
            self.service.publish(CLIP, self.deadline)
        self.assertEqual(self.run.call_count, 2)
        self.assertFalse(Path(self.run.call_args.kwargs["cwd"]).exists())

    def test_config_check_uses_local_metadata_and_rechecks_the_mount(self):
        with patch.object(Path, "open", side_effect=AssertionError("opened a credential")):
            self.service.validate_config()
        with patch.object(Path, "is_file", side_effect=PermissionError("private")):
            with self.assertRaisesRegex(RuntimeError, "SFTP") as error:
                self.service.validate_config()
            self.assertNotIn("private", str(error.exception))
        (self.auth / "known_hosts").unlink()
        with self.assertRaisesRegex(RuntimeError, "SFTP"):
            self.service.publish(CLIP, self.deadline)
        self.run.assert_not_called()

    def test_input_and_configuration_checks_precede_transfer(self):
        for value in (b"", b"x" * (transfer.MAX_VIDEO_BYTES + 1)):
            with self.assertRaises(ValueError):
                self.service.publish(value, self.deadline)
        for key, value in (("Q1_ROBOT_IP", "host"), ("Q1_SCREEN_SFTP_USER", "-oProxyCommand"),
                           ("Q1_SCREEN_SFTP_DIR", "/home"), ("Q1_SCREEN_SFTP_DIR", "/home/user"),
                           ("Q1_SCREEN_SFTP_DIR", "/a/../b"), ("Q1_SCREEN_SFTP_DIR", "/a\nrm x")):
            with patch.dict(os.environ, {key: value}), self.assertRaises(ValueError):
                self.service.publish(CLIP, self.deadline)
        for name in ("id_ed25519", "known_hosts"):
            (self.auth / name).unlink()
            with self.assertRaises(RuntimeError):
                self.service.publish(CLIP, self.deadline)
            (self.auth / name).touch()
        with self.assertRaisesRegex(RuntimeError, "超时"):
            self.service.publish(CLIP, time.monotonic() - 1)
        self.run.assert_not_called()

    def test_subprocess_failure_is_bounded_sanitized_and_not_retried(self):
        for error in (subprocess.TimeoutExpired("private", 5),
                      subprocess.CalledProcessError(1, "private"), OSError("private")):
            self.run.reset_mock()
            self.run.side_effect = error
            with self.assertRaises(RuntimeError) as raised:
                self.service.publish(CLIP, self.deadline)
            self.assertNotIn("private", str(raised.exception))
            self.run.assert_called_once()
            self.assertFalse(self.service.lock.locked())

    def test_sweep_only_removes_expired_managed_names(self):
        now = 1800000000
        old = f"motus-{now - transfer.RETENTION}-{'a' * 32}"
        current = old.replace(str(now - transfer.RETENTION), str(now))
        names = [old + ".mp4", old + ".part", current + ".mp4", "user.mp4", old + ".mp4.bak",
                 "../" + old + ".part", old + ".mp4 extra", "motus-0-deadbeef.part"]
        self.run.return_value.stdout = "".join(
            f"-rw-r--r-- ? 0 0 1 Dec 22 10:00 {name}\n" for name in names).encode()
        with patch("screen_transfer.time.time", return_value=now):
            self.assertEqual(self.service._sweep(self.deadline), 1)
        self.assertEqual(self.run.call_args.kwargs["input"].decode(),
                         f"@cd /incoming\n@rm {old}.mp4\n@rm {old}.part\n")

    def test_recent_clips_at_capacity_are_preserved(self):
        self.run.return_value.stdout = "".join(
            f"-rw-r--r-- ? 0 0 1 Dec 22 10:00 motus-{int(time.time())}-{i:032x}.mp4\n"
            for i in range(transfer.MAX_CLIPS)).encode()
        with self.assertRaisesRegex(RuntimeError, "上限"):
            self.service.publish(CLIP, self.deadline)
        self.run.assert_called_once()

    def test_only_the_current_idle_timer_can_sweep(self):
        self.service.timer = current = Mock()
        with patch("screen_transfer.threading.current_thread", side_effect=[Mock(), current]):
            self.service._on_idle()
            self.run.assert_not_called()
            self.service._on_idle()
            self.run.assert_called_once()
        self.assertIsNone(self.service.timer)

    def test_stop_cancels_idle_cleanup_and_closes_publisher(self):
        self.service.timer = timer = Mock()
        self.service.stop()
        timer.cancel.assert_called_once()
        with patch("screen_transfer.threading.current_thread", return_value=timer):
            self.service._on_idle()
        with self.assertRaisesRegex(RuntimeError, "关闭"):
            self.service.publish(CLIP, self.deadline)
        self.run.assert_not_called()

    def test_stop_during_upload_does_not_wait_for_io_or_start_rename(self):
        uploading, release = threading.Event(), threading.Event()
        outcomes = []

        def batch(cmd, **options):
            if options["cwd"]:
                uploading.set()
                release.wait(4)
                (Path(options["cwd"]) / "check.mp4").write_bytes(CLIP)
            return subprocess.CompletedProcess(cmd, 0, b"")

        def publish():
            try:
                outcomes.append(self.service.publish(CLIP, self.deadline))
            except RuntimeError as exc:
                outcomes.append(str(exc))

        self.run.side_effect = batch
        sender = threading.Thread(target=publish, daemon=True)
        stop = threading.Thread(target=self.service.stop, daemon=True)
        sender.start()
        try:
            self.assertTrue(uploading.wait(1))
            stop.start()
            stop.join(1)
            self.assertFalse(stop.is_alive(), "stop is blocked by an SFTP batch")
        finally:
            release.set()
            sender.join(2)
            if stop.ident is not None:
                stop.join(2)
        self.assertEqual(len(outcomes), 1)
        self.assertIn("关闭", outcomes[0])
        self.assertEqual(self.run.call_count, 2)  # Listing and upload only.
        self.assertTrue(self.service.timer.finished.is_set())

    def test_no_arbitrary_picture_paths_or_nonregular_downloads(self):
        base = transfer.PLAYER_DIR
        for name in ("../x.png", "x.png\nrm a.png", "-x.png", "x.png/a.png", "x.*", "x.mp4"):
            with self.assertRaises(ValueError):
                self.service.read_picture(f"{base}/{name}", 100, self.deadline)
        self.run.assert_not_called()
        for mode, size in (("l", 4), ("d", 8), ("-", 0), ("-", 101)):
            self.run.reset_mock()
            self.run.return_value.stdout = f"{mode}rw-r--r-- ? 0 0 {size} Dec 22 10:00 a.png\n".encode()
            with self.assertRaises(ValueError):
                self.service.read_picture(f"{base}/a.png", 100, self.deadline)
            self.run.assert_called_once()

    @unittest.skipUnless(SERVER and shutil.which("sftp"), "set Q1_TEST_SFTP_SERVER for local OpenSSH")
    def test_real_openssh_subsystem_via_stdio(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as directory:
            remote = Path(directory)
            os.environ["Q1_SCREEN_SFTP_DIR"] = directory
            old = remote / ("motus-1000000000-" + "b" * 32 + ".part")
            old.touch()
            other = remote / "keep me.mp4"
            other.touch()
            folder = remote / ("motus-1000000000-" + "c" * 32 + ".mp4")
            folder.mkdir()
            link = remote / ("motus-1000000000-" + "d" * 32 + ".mp4")
            link.symlink_to(other)
            self.run.side_effect = lambda cmd, **kw: self.local_run(
                ["sftp", "-D", SERVER, "-q", "-b", "-"], **kw)
            path = self.service.publish(CLIP, self.deadline)
            result = remote / Path(path).name
            self.assertEqual(set(remote.iterdir()), {other, result, folder, link})
            self.assertEqual(result.read_bytes(), CLIP)
            self.assertEqual(result.stat().st_mode & 0o777, 0o644)
            (remote / "ok.png").write_bytes(b"img")
            (remote / "link.png").symlink_to("ok.png")
            read = self.service.read_picture
            self.assertEqual(read(transfer.PLAYER_DIR + "/ok.png", 3, self.deadline), b"img")
            with self.assertRaises(ValueError):
                read(transfer.PLAYER_DIR + "/link.png", 3, self.deadline)


if __name__ == "__main__":
    unittest.main()
