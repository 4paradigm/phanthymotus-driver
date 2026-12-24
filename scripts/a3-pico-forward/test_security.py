"""Offline checks for the A3 HDU relay. No SSH targets, credentials or live network."""
import configparser
import importlib.util
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch


HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hdu_forward", HERE / "hdu_forward.py")
relay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(relay)


class ForwardSecurityTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ca = self.root / "local ca"
        self.ca.write_text("local-test-ca")
        # Both executables are stubs. Capture each invocation, including retries.
        for name, body in (("ssh", 'cat > payload\nexit "$SSH_RC"'),
                           ("curl", 'printf "%s" "$HTTP_CODE"\nexit "$CURL_RC"'), ("sleep", "exit 0")):
            tool = self.root / name
            tool.write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" >> {name}.args\n{body}\n')
            tool.chmod(0o700)

    def launch(self, **overrides):
        env = {"PATH": f"{self.root}:/bin:/usr/bin", "HOME": str(self.root),
               "A3_HDU_IP": "192.0.2.10", "A3_HDU_SSH": "test-hdu",
               "A3_PICO_CA": str(self.ca), "SSH_RC": "0", "HTTP_CODE": "200", "CURL_RC": "0"}
        return subprocess.run(["/bin/bash", str(HERE / "forward.sh"), "start"],
                              env={**env, **overrides}, cwd=self.root, capture_output=True,
                              text=True, timeout=6)

    def test_launcher_limits_ssh_and_verifies_https_locally(self):
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        ssh = (self.root / "ssh.args").read_text().splitlines()
        for option in ("StrictHostKeyChecking=yes", "ForwardAgent=no",
                       "ForwardX11=no", "ClearAllForwardings=yes"):
            self.assertIn(option, ssh)
        self.assertEqual(ssh[-2:], ["test-hdu", "/usr/bin/python3 - start 192.0.2.10"])
        self.assertNotIn(str(self.ca), ssh)
        self.assertEqual((self.root / "payload").read_bytes(), (HERE / "hdu_forward.py").read_bytes())
        curl = (self.root / "curl.args").read_text().splitlines()
        self.assertEqual(curl[0], "-q")
        self.assertEqual(curl[curl.index("--noproxy") + 1], "*")
        self.assertEqual(curl[curl.index("--cacert") + 1], str(self.ca))
        self.assertEqual(curl[-1], "https://192.0.2.10:15743/onboarding")
        self.assertTrue({"-k", "--insecure", "-L", "--location"}.isdisjoint(curl))

    def test_invalid_inputs_never_reach_ssh(self):
        for bad in ({"A3_HDU_SSH": "-invalid"}, {"A3_HDU_IP": "hdu.local"}, {"A3_PICO_CA": "missing"}):
            with self.subTest(bad=bad):
                self.assertNotEqual(self.launch(**bad).returncode, 0)
                self.assertFalse((self.root / "ssh.args").exists())

    def test_ssh_failure_never_claims_https_success(self):
        self.assertNotEqual(self.launch(SSH_RC="255").returncode, 0)
        self.assertFalse((self.root / "curl.args").exists())

    def test_failed_tls_verification_never_reports_success(self):
        result = self.launch(CURL_RC="60", HTTP_CODE="000")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("未通过 HTTPS 验证", result.stderr)

    def test_redirect_does_not_validate_or_stop_a_preexisting_relay(self):
        result = self.launch(HTTP_CODE="302")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("可能仍在运行", result.stderr)
        self.assertNotIn(" stop", (self.root / "ssh.args").read_text())

    def test_destination_is_fixed_and_invalid_bindings_are_rejected_before_open(self):
        self.assertEqual(relay.UPSTREAM, ("10.42.10.11", 15743))
        self.assertEqual(relay.PORT, 15743)
        with patch.object(relay.socket, "socket") as sock:
            for ip in ("0.0.0.0", "224.0.0.1", "10.42.10.11", "::", "hdu"):
                with self.subTest(ip=ip), self.assertRaises(ValueError):
                    relay.start(self.root / "control.sock", ip)
            sock.assert_not_called()

    def test_non_private_or_symlink_state_directory_is_rejected(self):
        path = self.root / "state"
        path.mkdir()
        path.chmod(0o755)
        alias = self.root / "alias"
        alias.symlink_to(self.root, target_is_directory=True)
        for candidate in (path, alias):
            with self.subTest(path=candidate), patch.object(relay, "STATE_DIR", candidate), \
                    patch.object(os, "umask"), self.assertRaises(OSError):
                relay.run("status")
            self.assertFalse((candidate / "launch.lock").exists())

    def test_unit_is_unprivileged_and_uses_an_isolated_interpreter(self):
        unit = configparser.ConfigParser(interpolation=None)
        unit.read(HERE / "a3-pico-forward@.service")
        service = unit["Service"]
        self.assertEqual(service["User"], "agi")
        self.assertEqual(int(service["UMask"], 8), 0o077)
        self.assertTrue(service.getboolean("NoNewPrivileges"))
        self.assertEqual(service["ExecStart"].split(), [
            "/usr/bin/python3", "-I", "-B", "/usr/local/lib/a3-pico-forward/hdu_forward.py", "serve", "%i"])


if __name__ == "__main__":
    unittest.main()
