import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))

from hikvision_client import DeviceHTTPSConnection, Client, parse_xml, positive_id


class HikvisionClientTests(unittest.TestCase):
    def test_https_connects_to_device_ip_and_verifies_configured_name(self):
        raw = Mock()
        wrapped = Mock()
        context = Mock()
        context.wrap_socket.return_value = wrapped
        connection = DeviceHTTPSConnection(
            "device-certificate-name",
            connect_host="10.21.31.64",
            port=18443,
            timeout=2,
            context=context,
        )
        with patch("hikvision_client.socket.create_connection", return_value=raw) as create:
            connection.connect()
        create.assert_called_once_with(("10.21.31.64", 18443), 2, None)
        context.wrap_socket.assert_called_once_with(raw, server_hostname="device-certificate-name")
        self.assertIs(connection.sock, wrapped)

    def test_http_fails_closed_without_explicit_authorization(self):
        client = Client({
            "host": "10.21.31.64",
            "scheme": "http",
            "allow_plain_http": False,
        })
        with self.assertRaisesRegex(ValueError, "explicit isolated HTTP authorization"):
            client.request_response("/ISAPI/System/deviceInfo")

    def test_invalid_service_port_rejected_before_secret_read(self):
        client = Client({
            "host": "10.21.31.64",
            "scheme": "https",
            "https_port": 70000,
        })
        with self.assertRaisesRegex(ValueError, "invalid device service port"):
            client.request_response("/ISAPI/System/deviceInfo")

    def test_channel_ids_reject_bool_and_out_of_range(self):
        self.assertEqual(1, positive_id(1))
        for value in (True, False, 0, -1, 65536, "101"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                positive_id(value)

    def test_xml_parser_rejects_dtd_and_wrong_root(self):
        with self.assertRaisesRegex(ValueError, "DTD not supported"):
            parse_xml(b"<!DOCTYPE x [<!ENTITY e 'x'>]><DeviceInfo>&e;</DeviceInfo>", "DeviceInfo")
        with self.assertRaisesRegex(ValueError, "unexpected XML response"):
            parse_xml(b"<Wrong/>", "DeviceInfo")
        self.assertEqual("DeviceInfo", parse_xml(b"<DeviceInfo/>", "DeviceInfo").tag)


if __name__ == "__main__":
    unittest.main()
