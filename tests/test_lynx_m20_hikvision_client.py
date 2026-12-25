import io
import json
import unittest
from unittest.mock import patch

from deep_robotics.lynx_m20.hikvision_client import credentials_from_config, positive_id


class HikvisionClientTests(unittest.TestCase):
    def test_shared_secret_loader_is_bounded_and_rejects_invalid_pairs(self):
        cfg = {"credential_file": "/run/secrets/hikvision/m20_hikvision.json"}
        for body in (b"x" * 8193, b"[]", b'{"username":"demo","password":""}', b'{"invalid":'):
            with (
                self.subTest(size=len(body)),
                patch(
                    "deep_robotics.lynx_m20.hikvision_client.Path.open",
                    return_value=io.BytesIO(body),
                ),
            ):
                with self.assertRaises(ValueError):
                    credentials_from_config(cfg)
        body = json.dumps({"username": "synthetic", "password": "synthetic"}).encode()
        with patch(
            "deep_robotics.lynx_m20.hikvision_client.Path.open", return_value=io.BytesIO(body)
        ):
            self.assertEqual(("synthetic", "synthetic"), credentials_from_config(cfg))
        with self.assertRaises(ValueError):
            credentials_from_config({"credential_file": "/tmp/secret"})

    def test_channel_ids_reject_bool_and_out_of_range(self):
        self.assertEqual(1, positive_id(1))
        for value in (True, False, 0, -1, 65536, "101"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                positive_id(value)


if __name__ == "__main__":
    unittest.main()
