import sys
import io
import json
import unittest
from pathlib import Path
from unittest.mock import patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))

from deep_robotics.lynx_m20.hikvision_client import credentials_from_config
from deep_robotics.lynx_m20.hikvision_audio import tls_settings


class HikvisionClientTests(unittest.TestCase):
    def test_shared_secret_loader_is_bounded_and_rejects_invalid_pairs(self):
        cfg = {"credential_file": "/run/secrets/hikvision/m20_hikvision.json"}
        for body in (b"x"*8193, b"[]", b'{"username":"demo","password":""}', b'{"invalid":'):
            with self.subTest(size=len(body)), patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)):
                with self.assertRaises(ValueError):
                    credentials_from_config(cfg)
        body=json.dumps({"username":"synthetic","password":"synthetic"}).encode()
        with patch("deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)):
            self.assertEqual(("synthetic","synthetic"),credentials_from_config(cfg))
        with self.assertRaises(ValueError):
            credentials_from_config({"credential_file":"/tmp/secret"})

    def test_shared_tls_validation(self):
        for cfg in ({"tls_server_name":"bad/name"}, {"tls_ca_file":"/tmp/cert"}, {}):
            with self.assertRaises(ValueError):
                tls_settings(cfg)


if __name__ == "__main__":
    unittest.main()
