"""Exercise the image builder with an inert ZIP and no live downloads."""

from hashlib import sha256
from http.client import IncompleteRead
from io import BytesIO
import time
from unittest.mock import Mock
import zlib

import pytest

from dobot.cra.deploy import build_camera_sdk as build


SDK = b"PK\x05\x06" + bytes(18)  # Empty ZIP.
_encoder = zlib.compressobj(wbits=-15)
PACKED = _encoder.compress(SDK) + _encoder.flush()
MIRROR = "https://mirror.example.invalid/SDK.zip"


@pytest.fixture
def download(monkeypatch):
    monkeypatch.delenv("HIKROBOT_SDK_URL", raising=False)
    for prefix, data in (("PACKED", PACKED), ("SDK", SDK)):
        monkeypatch.setattr(build, prefix + "_SIZE", len(data))
        monkeypatch.setattr(build, prefix + "_SHA256", sha256(data).hexdigest())
    monkeypatch.setattr(time, "sleep", lambda _: None)
    request = Mock()
    monkeypatch.setattr(build, "urlopen", request)
    return request


def response(data=PACKED, status=206):
    stream = BytesIO(data)
    stream.status = status
    stream.geturl = lambda: MIRROR
    stream.headers = {"Content-Length": str(len(data))}
    if status == 206:
        end = build.OFFSET + len(PACKED) - 1
        stream.headers["Content-Range"] = f"bytes {build.OFFSET}-{end}/539599610"
    return stream


def test_sdk_range_retries_timeout_and_interrupted_read(download):
    broken = response()
    broken.read = Mock(side_effect=IncompleteRead(PACKED[:2]))
    download.side_effect = [TimeoutError(), broken, response()]
    assert build.fetch() == SDK
    assert download.call_count == 3
    for call in download.call_args_list:
        request = call.args[0]
        assert request.full_url.startswith("https://")
        assert request.get_header("Range") == f"bytes=250-{250 + len(PACKED) - 1}"


def test_repeated_network_errors_stop_after_three_tries(download):
    download.side_effect = TimeoutError()
    with pytest.raises(TimeoutError):
        build.fetch()
    assert download.call_count == 3


@pytest.mark.parametrize("digest", ["PACKED_SHA256", "SDK_SHA256"])
def test_each_digest_is_required_even_for_valid_compressed_data(download, monkeypatch, digest):
    monkeypatch.setattr(build, digest, "0" * 64)
    download.side_effect = lambda *args, **kwargs: response()
    with pytest.raises(ValueError):
        build.fetch()


@pytest.mark.parametrize("data", [PACKED[:-1], PACKED + b"x"])
def test_truncated_or_oversized_member_fails(download, data):
    download.side_effect = lambda *args, **kwargs: response(data)
    with pytest.raises(ValueError):
        build.fetch()


def test_server_ignoring_range_is_rejected(download):
    download.return_value = response(PACKED, 200)
    with pytest.raises(ValueError):
        build.fetch()


def test_wrong_content_range_rejected_even_with_correct_bytes(download):
    def shifted(*args, **kwargs):
        stream = response()
        stream.headers["Content-Range"] = f"bytes 0-{len(PACKED) - 1}/539599610"
        return stream

    download.side_effect = shifted
    with pytest.raises(ValueError):
        build.fetch()


def test_mirror_fetches_whole_pinned_zip(download, monkeypatch):
    monkeypatch.setenv("HIKROBOT_SDK_URL", MIRROR)
    download.return_value = response(SDK, 200)
    assert build.fetch() == SDK
    request = download.call_args.args[0]
    assert request.full_url == MIRROR
    assert not request.has_header("Range")


@pytest.mark.parametrize("data", [b"x" + SDK[1:], SDK[:-1], SDK + b"x"])
def test_mirror_cannot_bypass_zip_checks(download, monkeypatch, data):
    monkeypatch.setenv("HIKROBOT_SDK_URL", MIRROR)
    download.side_effect = lambda *args, **kwargs: response(data, 200)
    with pytest.raises(ValueError):
        build.fetch()


@pytest.mark.parametrize("url", ["http://mirror.example.invalid/SDK.zip", "file:///tmp/SDK.zip"])
def test_non_https_mirror_refused_before_io(download, monkeypatch, url):
    monkeypatch.setenv("HIKROBOT_SDK_URL", url)
    with pytest.raises(ValueError):
        build.fetch()
    download.assert_not_called()


@pytest.mark.parametrize("mirror", [False, True])
def test_redirect_to_http_rejected_before_read(download, monkeypatch, mirror):
    if mirror:
        monkeypatch.setenv("HIKROBOT_SDK_URL", MIRROR)
    stream = response(SDK, 200) if mirror else response()
    stream.geturl = lambda: "http://mirror.example.invalid/plaintext"
    stream.read = Mock(side_effect=AssertionError("must not read an insecure response"))
    download.return_value = stream
    with pytest.raises(ValueError):
        build.fetch()
    stream.read.assert_not_called()
