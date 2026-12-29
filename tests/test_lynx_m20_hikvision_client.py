import io
from unittest.mock import patch

import pytest

from deep_robotics.lynx_m20.hikvision_client import credentials_from_config

SECRET = b'{"username":"demo","password":"synthetic"}'


@pytest.mark.parametrize(
    "body", [SECRET.ljust(8193), b"[]", b'{"username":"u","password":""}', b"{"],
    ids=["oversized", "not-object", "empty-password", "malformed"],
)
def test_invalid_credentials(body):
    with patch("pathlib.Path.open", return_value=io.BytesIO(body)), pytest.raises(ValueError):
        credentials_from_config({})


def test_only_read_the_mounted_secret():
    with patch("pathlib.Path.open", return_value=io.BytesIO(SECRET)) as read:
        with pytest.raises(ValueError):
            credentials_from_config({"credential_file": "/tmp/secret"})
        read.assert_not_called()
        assert credentials_from_config({}) == ("demo", "synthetic")
