"""No-network checks for pinned SDK downloads and restricted ZIP extraction."""
import hashlib
import io
from pathlib import Path
import stat
import zipfile

import pytest
from rokae.helios import build_extract, build_fetch


def test_download_retries_then_uses_hash_verified_fallback(tmp_path, monkeypatch):
    data = b"verified payload"
    digest = hashlib.sha256(data).hexdigest()
    calls = []
    def fetch(dest, url):
        calls.append(url)
        Path(dest).write_bytes(b"partial")
        if len(calls) == 1:
            raise TimeoutError("socket stalled")
        if url == "primary":
            return "0" * 64
        Path(dest).write_bytes(data)
        return digest
    monkeypatch.setattr(build_fetch, "fetch", fetch)
    dest = tmp_path / "sdk.zip"
    assert build_fetch.main(dest, digest, "primary", "fallback") == 0
    assert calls == ["primary", "primary", "fallback"]
    assert dest.read_bytes() == data and not Path(str(dest) + ".part").exists()


def test_bad_hash_never_installs_download_and_cleans_partial(tmp_path, monkeypatch):
    def fetch(dest, url):
        Path(dest).write_bytes(b"wrong content")
        return "0" * 64
    monkeypatch.setattr(build_fetch, "fetch", fetch)
    dest = tmp_path / "sdk.zip"
    assert build_fetch.main(dest, "1" * 64, "primary") == 1
    assert not dest.exists() and not Path(str(dest) + ".part").exists()


def test_hash_required_before_any_download(tmp_path, monkeypatch):
    monkeypatch.setattr(build_fetch, "fetch", lambda *args: pytest.fail("must not download without hash"))
    with pytest.raises(ValueError, match="SHA256"):
        build_fetch.main(tmp_path / "sdk.zip", "", "primary")


def test_download_progress_and_socket_timeout(tmp_path, monkeypatch, capsys):
    payload = b"x" * (build_fetch.CHUNK * 3)
    response = io.BytesIO(payload)
    response.headers = {"Content-Length": str(len(payload))}
    def urlopen(url, timeout):
        assert timeout == build_fetch.TIMEOUT_S
        return response
    monkeypatch.setattr(build_fetch.urllib.request, "urlopen", urlopen)
    ticks = iter(range(0, 100, 3))
    monkeypatch.setattr(build_fetch.time, "monotonic", lambda: next(ticks))
    dest = tmp_path / "payload"
    assert build_fetch.fetch(dest, "source") == hashlib.sha256(payload).hexdigest()
    assert dest.read_bytes() == payload
    assert capsys.readouterr().out.count("downloaded") >= 2


def test_download_attempt_deadline(tmp_path, monkeypatch):
    response = io.BytesIO(b"x")
    response.headers = {}
    monkeypatch.setattr(build_fetch.urllib.request, "urlopen", lambda *a, **k: response)
    ticks = iter([0, build_fetch.ATTEMPT_TIMEOUT_S + 1])
    monkeypatch.setattr(build_fetch.time, "monotonic", lambda: next(ticks))
    with pytest.raises(TimeoutError, match="deadline"):
        build_fetch.fetch(tmp_path / "partial", "source")


def test_extracts_only_library_tree(tmp_path):
    archive = tmp_path / "sdk.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("base_sdk/lib/nav.so", b"nav")
        z.writestr("base_sdk/lib/sub/module.pyi", b"stub")
        z.writestr("base_sdk/doc/manual.txt", b"exclude")
        z.writestr("base_sdk/backend/server.py", b"exclude")
        z.writestr("base_sdk/examples/demo.py", b"exclude")
        z.writestr("other/lib/no.so", b"exclude")
    dest = tmp_path / "vmr/lib"
    assert build_extract.extract_lib(archive, dest) == 7
    assert sorted(str(p.relative_to(dest)) for p in dest.rglob("*") if p.is_file()) == ["nav.so", "sub/module.pyi"]


@pytest.mark.parametrize("symlink", [False, True])
def test_rejects_library_traversal_or_symlink_before_writing(tmp_path, symlink):
    archive = tmp_path / "sdk.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("base_sdk/lib/good.so", b"good")
        member = zipfile.ZipInfo("base_sdk/lib/link.so" if symlink else "base_sdk/lib/../../outside")
        if symlink:
            member.create_system = 3
            member.external_attr = (stat.S_IFLNK | 0o777) << 16
        z.writestr(member, "../../outside")
    dest = tmp_path / "lib"
    with pytest.raises(ValueError, match="unsafe"):
        build_extract.extract_lib(archive, dest)
    assert not dest.exists()


def test_rejects_archive_without_library_files(tmp_path):
    archive = tmp_path / "sdk.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("base_sdk/doc/manual", b"not a runtime")
    with pytest.raises(ValueError, match="no base_sdk/lib"):
        build_extract.extract_lib(archive, tmp_path / "lib")
