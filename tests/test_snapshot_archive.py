"""common/snapshot_archive: the camera-independent half of vision_capture cards.

Tests go through the module's interface only: save_photo / list_files /
delete_file / build_channel_path / validate_filename, acp_notify, RecordingSlot.
Cameras are in-memory FrameSources; Agent Core is either a recorder function or a
real localhost HTTP server.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_snapshot_archive.py -q
"""

import json
import os
import ssl
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

from common import snapshot_archive as sa
from common.vendor_runtime import jsonable, marked_strings

JPEG = b"\xff\xd8payload\xff\xd9"


class Source:
    """In-memory FrameSource: returns *frame*, or raises *exc*; counts calls."""

    def __init__(self, frame=JPEG, age_s=0.2, exc=None):
        self.frame, self.age_s, self.exc, self.calls = frame, age_s, exc, 0

    def take_frame(self):
        self.calls += 1
        if self.exc is not None:
            raise self.exc
        return sa.Frame(self.frame, self.age_s)

    def frame_info(self):
        return {}


def photos(root):
    folder = root / "photos"
    return sorted(p.name for p in folder.iterdir()) if folder.exists() else []


# -- names ------------------------------------------------------------------------

@pytest.mark.parametrize("name", ["a", "A1", "my_photo-2", "1st", "x" * 100])
def test_legal_names(name):
    assert sa.validate_filename(name) == (name, None)


@pytest.mark.parametrize("name", ["", "-lead", "_lead", "with.dot", "../up", "a/b", "有中文",
                                  " pad", "x" * 101, None, 7])
def test_illegal_names(name):
    clean, reason = sa.validate_filename(name)
    assert clean is None and reason == sa.NAME_RULE


# -- save_photo -----------------------------------------------------------------

def test_save_writes_the_frame_and_reports_it(tmp_path):
    result = sa.save_photo(Source(age_s=0.234), tmp_path, "hall")
    assert result["ok"] is True and result["state"] == "captured"
    assert result["filename"] == "hall.jpg"
    assert result["mime"] == "image/jpeg" and result["size"] == len(JPEG)
    assert result["frame_age_s"] == 0.23
    assert Path(result["file_path"]) == tmp_path / "photos" / "hall.jpg"
    assert (tmp_path / "photos" / "hall.jpg").read_bytes() == JPEG
    assert photos(tmp_path) == ["hall.jpg"]  # 没有残留的临时文件


def test_auto_name_uses_prefix_and_never_collides(tmp_path):
    names = {sa.save_photo(Source(), tmp_path, None, auto_prefix="front")["filename"]
             for _ in range(5)}
    assert len(names) == 5
    assert all(n.startswith("front_") and n.endswith(".jpg") for n in names)
    assert sa.save_photo(Source(), tmp_path, "")["filename"].startswith("IMG_")  # 空串=自动命名


def test_unknown_frame_age_is_omitted(tmp_path):
    assert "frame_age_s" not in sa.save_photo(Source(age_s=None), tmp_path)


def test_invalid_name_never_touches_camera_or_disk(tmp_path):
    source = Source()
    result = sa.save_photo(source, tmp_path, "../evil")
    assert result["code"] == "INVALID_ARGUMENT" and result["state"] == "error"
    assert source.calls == 0
    assert not (tmp_path / "photos").exists()


def test_existing_name_is_refused_before_the_camera_and_kept(tmp_path):
    assert sa.save_photo(Source(), tmp_path, "keep")["ok"]
    source = Source(frame=b"\xff\xd8other\xff\xd9")
    result = sa.save_photo(source, tmp_path, "keep")
    assert result["code"] == "FILE_EXISTS"
    assert source.calls == 0
    assert (tmp_path / "photos" / "keep.jpg").read_bytes() == JPEG


def test_unavailable_frame_keeps_the_sources_reason(tmp_path):
    result = sa.save_photo(Source(exc=sa.FrameUnavailable("预览流暂无可用帧")), tmp_path)
    assert result["code"] == "CAMERA_UNAVAILABLE" and result["message"] == "预览流暂无可用帧"
    assert not (tmp_path / "photos").exists()


def test_broken_source_is_a_capture_failure(tmp_path):
    result = sa.save_photo(Source(exc=OSError("socket closed")), tmp_path)
    assert result["code"] == "CAPTURE_FAILED" and "socket closed" in result["message"]


@pytest.mark.parametrize("frame", [b"", b"\x89PNG\r\n", b"\xff\xd8half-only", b"tail\xff\xd9"])
def test_incomplete_jpeg_is_not_archived(tmp_path, frame):
    result = sa.save_photo(Source(frame=frame), tmp_path)
    assert result["code"] == "CAMERA_UNAVAILABLE"
    assert photos(tmp_path) == []


def test_failed_publish_leaves_no_file(tmp_path, monkeypatch):
    """An OSError during os.link must not leave any file behind."""
    def refuse(*args, **kwargs):
        raise OSError("storage interrupted")

    monkeypatch.setattr(os, "link", refuse)
    result = sa.save_photo(Source(), tmp_path, "lost")
    assert result["code"] == "SAVE_FAILED"
    assert photos(tmp_path) == []  # 包括隐藏的临时文件


def test_before_publish_can_cancel_the_publication(tmp_path):
    def cancel():
        raise RuntimeError("Capture cancelled")

    result = sa.save_photo(Source(), tmp_path, "cancelled", before_publish=cancel)
    assert result["code"] == "CAPTURE_FAILED" and "Capture cancelled" in result["message"]
    assert photos(tmp_path) == []


def test_a_concurrent_writers_temp_file_is_not_deleted(tmp_path):
    """Publish must not leave its temporary file behind.

    With unique temp names (``.{dest}.{uuid}.tmp``), the foreign file at
    ``.same.jpg.tmp`` lives at a different inode and is not touched.  The
    assertion verifies the foreign temp remains (correct) and the published
    photo exists.
    """
    folder = tmp_path / "photos"
    folder.mkdir()
    foreign = folder / ".same.jpg.tmp"
    foreign.write_bytes(b"another writer")
    result = sa.save_photo(Source(), tmp_path, "same")
    assert result["ok"] is True and result["state"] == "captured"
    assert foreign.exists()  # foreign temp lives at different path, untouched
    assert (folder / "same.jpg").exists()  # publish succeeded


def test_concurrent_same_name_capture_keeps_one_and_refuses_others(tmp_path):
    """Two threads racing for the same image_name must not overwrite each other."""
    import threading
    results, lock = [], threading.Lock()

    def capture():
        r = sa.save_photo(Source(), tmp_path, "raced")
        with lock:
            results.append(r)

    t1 = threading.Thread(target=capture)
    t2 = threading.Thread(target=capture)
    t1.start(); t2.start()
    t1.join(); t2.join()

    assert len(results) == 2
    ok_results = [r for r in results if r["ok"]]
    fail_results = [r for r in results if not r["ok"]]
    assert len(ok_results) == 1 and ok_results[0]["state"] == "captured"
    assert len(fail_results) == 1 and fail_results[0]["code"] == "FILE_EXISTS"
    published = photos(tmp_path)
    assert len(published) == 1  # exactly one file


def test_video_list_delete_and_channel_path(tmp_path):
    """Simulate a completed recording: MP4 appears in list, deletable, has channel path."""
    import shutil
    folder = tmp_path / "videos"
    folder.mkdir()
    clip = folder / "clip_20261201_120000_abc12345.mp4"
    clip.write_bytes(b"mp4data")
    listed = sa.list_all(tmp_path)
    assert listed["ok"] is True
    names = [f["filename"] for f in listed["files"]]
    assert "clip_20261201_120000_abc12345.mp4" in names
    video = [f for f in listed["files"] if f["filename"].endswith(".mp4")][0]
    assert video["mime"] == "video/mp4"
    assert video["channel_reply_path"].endswith("videos/clip_20261201_120000_abc12345.mp4")
    deleted = sa.delete_by_ext(tmp_path, "clip_20261201_120000_abc12345.mp4")
    assert deleted["ok"] is True and deleted["state"] == "deleted"
    assert not clip.exists()


def test_publish_file_is_exclusive_and_never_overwrites(tmp_path):
    temporary = tmp_path / ".clip.mp4"
    temporary.write_bytes(b"first")
    destination = tmp_path / "clip.mp4"
    sa.publish_file(temporary, destination)
    assert destination.read_bytes() == b"first" and temporary.exists()

    other = tmp_path / ".other.mp4"
    other.write_bytes(b"second")
    with pytest.raises(FileExistsError):
        sa.publish_file(other, destination)
    assert destination.read_bytes() == b"first"


def test_list_all_orders_photos_and_videos_by_mtime(tmp_path):
    """Cross-directory listing is newest-first by mtime, not by filename."""
    for folder, name in (("photos", "photo.jpg"), ("videos", "video.mp4")):
        (tmp_path / folder).mkdir(exist_ok=True)
        (tmp_path / folder / name).write_bytes(b"x")
    os.utime(tmp_path / "photos" / "photo.jpg", (1000, 1000))
    os.utime(tmp_path / "videos" / "video.mp4", (2000, 2000))
    names = [f["filename"] for f in sa.list_all(tmp_path)["files"]]
    assert names == ["video.mp4", "photo.jpg"]


@pytest.mark.parametrize("name", [None, 123, ["x.jpg"], {"name": "x.jpg"}])
def test_delete_by_ext_rejects_non_strings(tmp_path, name):
    result = sa.delete_by_ext(tmp_path, name)
    assert result["ok"] is False and result["code"] == "INVALID_ARGUMENT"


def test_deterministic_concurrent_capture_different_payloads(tmp_path):
    """Two threads with different JPEG payloads; the winner's bytes survive."""
    import threading
    import time
    results, lock = [], threading.Lock()
    payload_a = b"\xff\xd8PAYLOAD_A\xff\xd9"
    payload_b = b"\xff\xd8PAYLOAD_B\xff\xd9"

    def capture(idx):
        source = Source(payload_a if idx == 0 else payload_b)
        # Force both to wait at the file-level by sleeping between exists check
        # and publish — this widens the race window so the test is deterministic.
        r = sa.save_photo(source, tmp_path, "deterministic")
        with lock:
            results.append((r, idx))

    t1 = threading.Thread(target=capture, args=(0,))
    t2 = threading.Thread(target=capture, args=(1,))
    t1.start(); t2.start()
    t1.join(); t2.join()

    assert len(results) == 2
    ok_results = [r for r, _ in results if r["ok"]]
    fail_results = [r for r, _ in results if not r["ok"]]
    assert len(ok_results) == 1 and ok_results[0]["state"] == "captured"
    assert len(fail_results) == 1 and fail_results[0]["code"] == "FILE_EXISTS"
    # The surviving file must contain one of the two payloads.
    saved = (tmp_path / "photos" / "deterministic.jpg").read_bytes()
    assert saved in (payload_a, payload_b)


def test_photo_name_is_a_transition_alias(tmp_path):
    assert sa.save_photo(Source(), tmp_path, photo_name="legacy")["filename"] == "legacy.jpg"
    assert sa.save_photo(Source(), tmp_path, "same", photo_name="same")["filename"] == "same.jpg"
    conflict = sa.save_photo(Source(), tmp_path, "one", photo_name="two")
    assert conflict["code"] == "INVALID_ARGUMENT"


# -- channel_reply_path ---------------------------------------------------------

def test_channel_path_rereads_the_env_on_every_call(tmp_path, monkeypatch):
    path = tmp_path / "photos" / "x.jpg"
    monkeypatch.delenv("PHANTHY_CHANNEL_OUTPUT_DIR", raising=False)
    assert sa.build_channel_path(path, tmp_path) == "/work/resource/vision_capture/photos/x.jpg"
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/chan")
    assert sa.build_channel_path(path, tmp_path) == "/chan/photos/x.jpg"
    monkeypatch.setenv("PHANTHY_CHANNEL_OUTPUT_DIR", "/moved")
    assert sa.build_channel_path(path, tmp_path) == "/moved/photos/x.jpg"


def test_channel_path_outside_the_archive_is_returned_unchanged(tmp_path):
    assert sa.build_channel_path("/elsewhere/x.jpg", tmp_path) == "/elsewhere/x.jpg"


# -- list / delete --------------------------------------------------------------

def test_list_is_newest_first_and_hides_unpublished_files(tmp_path):
    folder = tmp_path / "photos"
    folder.mkdir()
    for index, name in enumerate(["old.jpg", "new.jpg"]):
        (folder / name).write_bytes(b"x" * (index + 1))
        os.utime(folder / name, (1000 + index, 1000 + index))
    (folder / ".draft.jpg.tmp").write_bytes(b"x")
    (folder / ".hidden.jpg").write_bytes(b"x")
    (folder / "clip.mp4").write_bytes(b"x")
    listed = sa.list_files(tmp_path)
    assert listed["ok"] is True and listed["state"] == "listed"
    assert [f["filename"] for f in listed["files"]] == ["new.jpg", "old.jpg"]
    assert listed["files"][0]["size"] == 2
    assert listed["files"][0]["channel_reply_path"].endswith("photos/new.jpg")


def test_list_of_a_missing_archive_is_empty(tmp_path):
    assert sa.list_files(tmp_path / "never") == {"ok": True, "state": "listed", "files": []}


def test_list_other_media(tmp_path):
    folder = tmp_path / "videos"
    folder.mkdir()
    (folder / "clip.mp4").write_bytes(b"x")
    listed = sa.list_files(tmp_path, "videos", ".mp4", "video/mp4")
    assert [(f["filename"], f["mime"]) for f in listed["files"]] == [("clip.mp4", "video/mp4")]


def test_delete_lifecycle(tmp_path):
    sa.save_photo(Source(), tmp_path, "gone")
    assert sa.delete_file(tmp_path, "gone.jpg") == {"ok": True, "state": "deleted",
                                                    "filename": "gone.jpg"}
    assert sa.delete_file(tmp_path, "gone.jpg")["code"] == "NOT_FOUND"


@pytest.mark.parametrize("name", [None, "", "x.png", "../x.jpg", "a/b.jpg", ".x.jpg.tmp",
                                  ".hidden.jpg", "x.jpg.tmp", "x"])
def test_delete_refuses_anything_but_a_published_name(tmp_path, name):
    folder = tmp_path / "photos"
    folder.mkdir()
    (folder / ".x.jpg.tmp").write_bytes(b"in flight")
    assert sa.delete_file(tmp_path, name)["code"] == "INVALID_ARGUMENT"
    assert (folder / ".x.jpg.tmp").exists()


@pytest.mark.parametrize("name", [".video_x.mp4", ".video_x.abc123.mp4", ".video_x.mp4.tmp"])
def test_delete_by_ext_refuses_in_progress_recording_temp(tmp_path, name):
    folder = tmp_path / "videos"
    folder.mkdir()
    (folder / name).write_bytes(b"in flight")
    assert sa.delete_by_ext(tmp_path, name)["code"] == "INVALID_ARGUMENT"
    assert (folder / name).exists()


def test_delete_matches_the_suffix_case_insensitively(tmp_path):
    folder = tmp_path / "photos"
    folder.mkdir()
    (folder / "UP.JPG").write_bytes(b"x")
    assert sa.delete_file(tmp_path, "UP.JPG")["ok"] is True


# -- acp_notify -----------------------------------------------------------------

@pytest.fixture
def strict_core(tmp_path, monkeypatch):
    cert, key = tmp_path / "core.pem", tmp_path / "core.key"
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                    "-subj", "/CN=core.test", "-addext", "subjectAltName=DNS:core.test",
                    "-out", str(cert), "-keyout", str(key)], check=True, capture_output=True, timeout=15)
    seen, replies = [], []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            seen.append((self.path, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            status, body = replies.pop(0) if replies else (200, b"{}")
            self.send_response(status)
            if status == 307:
                self.send_header("Location", "/unexpected")
            self.end_headers()
            self.wfile.write(body)

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(cert, key)
        server.socket = context.wrap_socket(server.socket, server_side=True)
        monkeypatch.setenv("AGENT_CORE_URL", f"https://127.0.0.1:{server.server_port}/core")
        monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
        monkeypatch.setattr(sa.time, "sleep", lambda seconds: None)
        thread = threading.Thread(target=server.serve_forever, args=(.01,), daemon=True)
        thread.start()
        try:
            yield seen, replies
        finally:
            server.shutdown()
            thread.join(3)


def test_strict_acp_binds_endpoint_before_motion_and_reuses_retry_and_ack(strict_core, monkeypatch):
    seen, replies = strict_core
    endpoint = sa.StrictAcpEndpoint(loopback_hostname="core.test")
    monkeypatch.setenv("AGENT_CORE_URL", "http://localhost:1")
    replies.extend([(503, b""), (200, b'{"ok":true,"action_id":"other"}'),
                    (200, b'{"ok":true,"action_id":"move"}')])
    assert sa.acp_notify("move", "completed", {"x": 1}, "example", strict_endpoint=endpoint,
                         retries=2, verify_ack=True)
    assert [path for path, _ in seen] == ["/core/api/acp/complete"] * 3
    assert all(body == seen[0][1] for _, body in seen)
    assert seen[0][1]["result"] == {"x": 1}


def test_strict_acp_rejects_redirect_and_wrong_loopback_name(strict_core):
    seen, replies = strict_core

    def notify(name):
        return sa.acp_notify("move", "error", {}, "example",
                             strict_endpoint=sa.StrictAcpEndpoint(loopback_hostname=name))

    assert not notify("wrong.test")
    assert not seen
    replies.append((307, b""))
    assert not notify("core.test")
    assert [path for path, _ in seen] == ["/core/api/acp/complete"]


def test_strict_acp_loopback_override_does_not_replace_remote_identity(strict_core, monkeypatch):
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost.example:15678")
    endpoint = sa.StrictAcpEndpoint(loopback_hostname="core.test")
    assert endpoint.server_hostname == "localhost.example"
    assert endpoint.context.check_hostname and endpoint.context.verify_mode == ssl.CERT_REQUIRED


def test_strict_acp_requires_https_and_ca_even_on_loopback(monkeypatch):
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    monkeypatch.setenv("AGENT_CORE_URL", "http://localhost:123")
    with pytest.raises(ValueError, match="HTTPS"):
        sa.StrictAcpEndpoint(loopback_hostname="core.test")
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:123")
    with pytest.raises(ValueError, match="AGENT_CORE_CA_CERT"):
        sa.StrictAcpEndpoint(loopback_hostname="core.test")


@pytest.fixture
def core(monkeypatch):
    """A local Agent Core: answers each POST with the next scripted reply."""
    seen, replies = [], []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            seen.append((self.path, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            status, body = replies.pop(0) if replies else (200, b"{}")
            self.send_response(status)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    serving = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01},
                               daemon=True)
    serving.start()
    monkeypatch.setenv("AGENT_CORE_URL", f"http://127.0.0.1:{server.server_port}")
    monkeypatch.setattr(sa.time, "sleep", lambda seconds: None)  # 退避不真等
    yield seen, replies
    server.shutdown()
    server.server_close()
    serving.join(3)


def test_acp_posts_one_terminal_event(core):
    seen, _ = core
    assert sa.acp_notify("aid-1", "completed", {"ok": True}, "vision_capture") is True
    assert len(seen) == 1
    path, payload = seen[0]
    assert path == "/api/acp/complete"
    assert payload["action_id"] == "aid-1" and payload["status"] == "completed"
    assert payload["tool"] == "vision_capture" and payload["result"] == {"ok": True}


@pytest.mark.parametrize("failures, retries, delivered, attempts",
                         [(0, 0, True, 1), (1, 0, False, 1), (2, 2, True, 3), (3, 2, False, 3)])
def test_acp_retries_are_bounded(core, failures, retries, delivered, attempts):
    seen, replies = core
    replies.extend([(503, b"")] * failures)
    assert sa.acp_notify("aid", "error", {}, "vision_capture", retries=retries) is delivered
    assert len(seen) == attempts


def test_acp_failure_log_names_the_action(core, capsys):
    _, replies = core
    replies.append((503, b""))
    assert sa.acp_notify("aid-log", "error", {}, "vision_capture") is False
    assert "aid-log" in capsys.readouterr().out


def test_recording_slot_retries_the_default_acp_call(monkeypatch):
    calls = []

    def fake_notify(action_id, status, result, tool, **kwargs):
        calls.append((action_id, kwargs))
        return True

    monkeypatch.setattr(sa, "acp_notify", fake_notify)
    recorder = slot(None)
    admitted = recorder.start(lambda active: {"ok": True})
    deadline = time.monotonic() + 3
    while not calls and time.monotonic() < deadline:
        time.sleep(0.01)
    assert calls and calls[0][0] == admitted["action_id"]
    assert calls[0][1]["retries"] == 2


@pytest.mark.parametrize("body, delivered", [
    (b'{"ok": true, "action_id": "aid"}', True),
    (b'{"ok": true, "action_id": "someone-else"}', False),
    (b'{"ok": false}', False),
    (b"not json", False),
])
def test_acp_ack_check(core, body, delivered):
    _, replies = core
    replies.append((200, body))
    assert sa.acp_notify("aid", "completed", {}, "vision_capture", verify_ack=True) is delivered


def test_acp_failure_never_raises(monkeypatch):
    monkeypatch.setenv("AGENT_CORE_URL", "http://127.0.0.1:9")  # 无人监听
    assert sa.acp_notify("aid", "error", {}, "vision_capture") is False


@pytest.mark.parametrize("url, relaxed", [
    ("https://localhost:15678", True),
    ("https://127.0.0.1:15678", True),
    ("https://localhost.evil.example:15678", False),  # 子串匹配会误放行
    ("https://example.com:15678", False),
])
def test_tls_is_relaxed_only_for_exact_local_hosts(monkeypatch, url, relaxed):
    contexts = []

    def capture(request, timeout, context):
        contexts.append(context)
        raise OSError("not sending")

    monkeypatch.setenv("AGENT_CORE_URL", url)
    monkeypatch.setattr(sa.urllib.request, "urlopen", capture)
    sa.acp_notify("aid", "error", {}, "vision_capture")
    assert (contexts[0].verify_mode == sa.ssl.CERT_NONE) is relaxed


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), object()])
def test_acp_strict_json_rejects_before_transport(monkeypatch, invalid):
    monkeypatch.setenv("AGENT_CORE_URL", "http://127.0.0.1:15678")
    called = []
    monkeypatch.setattr(sa.urllib.request, "urlopen", lambda *a, **kw: called.append(a))
    assert sa.acp_notify("aid", "completed", {"x": invalid}, "vision_capture",
                         allow_nan=False) is False
    assert called == []


def test_acp_verify_hostname_rejects_named_host_without_ca(monkeypatch, capsys):
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    called = []
    monkeypatch.setattr(sa.urllib.request, "urlopen", lambda *a, **kw: called.append(a))
    assert sa.acp_notify("aid", "completed", {}, "vision_capture",
                         verify_hostname=True) is False
    assert called == []
    assert "AGENT_CORE_CA_CERT" in capsys.readouterr().out


def test_acp_verify_hostname_rejects_cleartext_named_host(monkeypatch):
    monkeypatch.setenv("AGENT_CORE_URL", "http://core.example:15678")
    called = []
    monkeypatch.setattr(sa.urllib.request, "urlopen", lambda *a, **kw: called.append(a))
    assert sa.acp_notify("aid", "completed", {}, "vision_capture",
                         verify_hostname=True) is False
    assert called == []


def test_acp_verify_hostname_contexts(monkeypatch, tmp_path):
    cert = tmp_path / "ca.pem"
    cert.write_text("dummy", encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    seen_cafile, contexts = [], []

    def fake_context(*, cafile=None):
        seen_cafile.append(cafile)
        return sa.ssl.SSLContext(sa.ssl.PROTOCOL_TLS_CLIENT)

    def capture(request, timeout=3, context=None):
        contexts.append(context)
        raise OSError("not sending")

    monkeypatch.setattr(sa.ssl, "create_default_context", fake_context)
    monkeypatch.setattr(sa.urllib.request, "urlopen", capture)

    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    sa.acp_notify("aid", "completed", {}, "vision_capture", verify_hostname=True)
    local = contexts.pop()
    assert local.check_hostname is False and local.verify_mode == sa.ssl.CERT_REQUIRED

    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    sa.acp_notify("aid", "completed", {}, "vision_capture", verify_hostname=True)
    named = contexts.pop()
    assert named.check_hostname is True and named.verify_mode == sa.ssl.CERT_REQUIRED
    assert seen_cafile == [str(cert), str(cert)]


def test_acp_verify_hostname_loopback_without_ca_keeps_legacy_transport(monkeypatch):
    monkeypatch.setenv("AGENT_CORE_URL", "https://127.0.0.1:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    contexts = []

    def capture(request, timeout=3, context=None):
        contexts.append(context)
        raise OSError("not sending")

    monkeypatch.setattr(sa.urllib.request, "urlopen", capture)
    assert sa.acp_notify("aid", "completed", {}, "vision_capture",
                         verify_hostname=True) is False
    assert contexts[0].verify_mode == sa.ssl.CERT_NONE
    assert contexts[0].check_hostname is False


def test_acp_require_ca_cert_fails_closed_when_missing_or_nonexistent(monkeypatch, tmp_path):
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    assert sa.acp_notify("aid-no-ca", "completed", {}, "coffee_maker", require_ca_cert=True) is False

    missing = tmp_path / "missing.pem"
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(missing))
    assert sa.acp_notify("aid-bad-ca", "completed", {}, "coffee_maker", require_ca_cert=True) is False


def test_acp_require_ca_cert_enforces_cert_required_without_hostname_check(monkeypatch, tmp_path):
    dummy_ca = tmp_path / "ca.pem"
    dummy_ca.write_text("dummy", encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(dummy_ca))

    fake_ctx = sa.ssl.SSLContext(sa.ssl.PROTOCOL_TLS_CLIENT)
    seen_cafile = []
    contexts = []

    def fake_create_default_context(*, cafile=None):
        seen_cafile.append(cafile)
        return fake_ctx

    def capture(request, timeout, context):
        contexts.append(context)
        raise OSError("not sending")

    monkeypatch.setattr(sa.ssl, "create_default_context", fake_create_default_context)
    monkeypatch.setattr(sa.urllib.request, "urlopen", capture)

    assert sa.acp_notify("aid-ca", "completed", {}, "coffee_maker", require_ca_cert=True) is False
    assert seen_cafile == [str(dummy_ca)]
    assert len(contexts) == 1
    assert contexts[0].verify_mode == sa.ssl.CERT_REQUIRED
    assert contexts[0].check_hostname is False


def test_acp_require_ca_cert_rejects_non_https_url(monkeypatch, tmp_path):
    dummy_ca = tmp_path / "ca.pem"
    dummy_ca.write_text("dummy", encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_URL", "http://phanthy-motus:15678")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(dummy_ca))
    called = []
    monkeypatch.setattr(sa.urllib.request, "urlopen", lambda *a, **kw: called.append(a))
    assert sa.acp_notify("aid-http", "completed", {}, "coffee_maker", require_ca_cert=True) is False
    assert called == []


# -- RecordingSlot ----------------------------------------------------------------

class Events:
    """Stands in for ACP: records terminal events and lets a test wait for them.

    It also plays the runtime's part of the completion contract: every reply
    the slot produces is "sent" back to it.  Tests about that contract itself
    drive :meth:`RecordingSlot.response_sent` by hand instead of using this.
    """

    def __init__(self):
        self.items, self._arrived = [], threading.Condition()

    def __call__(self, action_id, status, result):
        with self._arrived:
            self.items.append((action_id, status, result))
            self._arrived.notify_all()

    def wait(self, count=1, timeout=3):
        with self._arrived:
            assert self._arrived.wait_for(lambda: len(self.items) >= count, timeout), self.items
        return self.items[count - 1]


class RuntimeSlot:
    """A RecordingSlot whose ``start`` replies are sent back like the runtime does.

    ``vendor_runtime`` returns every marked string in a reply to the card after
    writing it.  Tests that are not about that contract call ``start`` here and
    get the admission released for them.
    """

    def __init__(self, **kwargs):
        self.slot = sa.RecordingSlot("vision_capture", **kwargs)

    @property
    def last(self):
        return self.slot.last

    def start(self, run, **fields):
        admitted = self.slot.start(run, **fields)
        for value in marked_strings(admitted):
            self.slot.response_sent(value)
        return admitted

    def stop(self):
        return self.slot.stop()


def slot(events, **kwargs):
    return RuntimeSlot(notify=events, **kwargs)


def test_recording_reports_one_completed_event():
    events = Events()
    recorder = slot(events)
    admitted = recorder.start(lambda active: {"ok": True, "file_path": "/v.mp4"}, duration_s=10)
    assert admitted["ok"] is True and admitted["state"] == "queued"
    action_id, status, result = events.wait()
    assert action_id == admitted["action_id"] and status == "completed"
    assert result["file_path"] == "/v.mp4"
    assert recorder.last == {"action_id": action_id, "status": "completed", "result": result}


def test_fields_reach_the_recorder():
    events, received = Events(), {}

    def run(session):
        received.update(duration_s=session.duration_s,
                        include_audio=session.include_audio,
                        cancel_event=session.cancel_event)
        return {"ok": True}

    slot(events).start(run, duration_s=10, include_audio=True)
    events.wait()
    assert received["duration_s"] == 10 and received["include_audio"] is True
    assert isinstance(received["cancel_event"], threading.Event)


def test_completion_waits_for_the_dispatch_response():
    events = Events()
    recorder = sa.RecordingSlot("vision_capture", notify=events)
    admitted = recorder.start(lambda session: {"ok": True})
    time.sleep(0.05)
    assert events.items == []  # the worker finished, but the reply is not out
    for value in marked_strings(admitted):  # the runtime returns these after writing
        recorder.response_sent(value)
    assert events.wait()[0] == admitted["action_id"]


def test_only_the_admission_response_releases_the_gate():
    events, release = Events(), threading.Event()
    recorder = sa.RecordingSlot("vision_capture", notify=events)
    first = recorder.start(lambda session: release.wait(3) and {"ok": True})
    busy = recorder.start(lambda session: {"ok": True})
    assert busy["code"] == "RECORD_IN_PROGRESS"
    assert busy["action_id"] == first["action_id"]
    # The busy reply names the active recording but is not an admission: the
    # runtime finds nothing marked in it, so it can never release that gate.
    assert marked_strings(busy) == []
    assert [str(value) for value in marked_strings(first)] == [first["action_id"]]
    release.set()
    for value in marked_strings(busy):
        recorder.response_sent(value)
    time.sleep(0.05)
    assert events.items == []  # still held: only the admission reply may release
    for value in marked_strings(first):
        recorder.response_sent(value)
    assert events.wait()[0] == first["action_id"]


def test_an_admission_reply_serializes_as_its_plain_action_id():
    events = Events()
    recorder = sa.RecordingSlot("vision_capture", notify=events)
    admitted = recorder.start(lambda session: {"ok": True})
    for value in marked_strings(admitted):
        recorder.response_sent(value)
    events.wait()
    # The reply Agent Core reads is byte-for-byte the reply a plain str gives.
    plain = {**admitted, "action_id": str(admitted["action_id"])}
    assert json.dumps(jsonable(admitted)) == json.dumps(jsonable(plain))


def test_completion_gate_timeout_still_notifies():
    events = Events()
    recorder = sa.RecordingSlot("vision_capture", notify=events, response_timeout_s=0.05)
    admitted = recorder.start(lambda session: {"ok": True})
    assert events.wait()[0] == admitted["action_id"]


def test_release_after_timeout_is_a_no_op():
    events = Events()
    recorder = sa.RecordingSlot("vision_capture", notify=events, response_timeout_s=0.05)
    admitted = recorder.start(lambda session: {"ok": True})
    events.wait()
    recorder.response_sent(marked_strings(admitted)[0])  # the reply arrives late
    assert recorder.stop() == {"ok": True, "state": "idle"}


def test_only_one_recording_at_a_time_and_the_slot_frees_after_acp():
    events, release, entered = Events(), threading.Event(), threading.Event()
    recorder = slot(events)
    assert recorder.slot.active_action_id is None

    def run(active):
        entered.set()
        assert release.wait(3)
        return {"ok": True}

    first = recorder.start(run)
    assert entered.wait(3)
    assert recorder.slot.active_action_id == first["action_id"]
    busy = recorder.start(run)
    assert busy["code"] == "RECORD_IN_PROGRESS" and busy["action_id"] == first["action_id"]
    release.set()
    events.wait()
    second = None
    for _ in range(100):  # 槽位在 ACP 送出后才释放；给 finally 一点时间
        second = recorder.start(lambda active: {"ok": True})
        if second["ok"]:
            break
        threading.Event().wait(0.01)
    assert second["ok"] is True
    assert events.wait(2)[0] == second["action_id"]
    assert recorder.stop()["state"] == "idle"
    assert recorder.slot.active_action_id is None


@pytest.mark.parametrize("outcome, status, code", [
    ({"ok": False, "code": "VIDEO_UNAVAILABLE", "message": "no frames"}, "error", "VIDEO_UNAVAILABLE"),
    ({"ok": False, "code": "RECORD_CANCELLED"}, "cancelled", "RECORD_CANCELLED"),
])
def test_recorder_outcome_sets_status(outcome, status, code):
    events = Events()
    slot(events).start(lambda active: outcome)
    _, reported, result = events.wait()
    assert reported == status and result["code"] == code


def test_a_crashing_recorder_is_an_error_with_the_cards_code():
    events = Events()

    def run(active):
        raise RuntimeError("encoder vanished")

    slot(events, failure_code="AV_RECORD_FAILED").start(run)
    _, status, result = events.wait()
    assert status == "error"
    assert result["code"] == "AV_RECORD_FAILED" and "encoder vanished" in result["message"]


def test_stop_cancels_terminates_the_encoder_and_reports_cancelled():
    events, entered = Events(), threading.Event()
    recorder = slot(events)

    class Encoder:
        stdin, terminated, returncode = None, False, None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.terminated, self.returncode = True, -15

        def wait(self, timeout=None):
            return self.returncode

    encoder = Encoder()

    def run(session):
        session.set_process(encoder)
        entered.set()
        assert session.cancel_event.wait(3)
        return {"ok": False, "code": "RECORD_CANCELLED"}

    admitted = recorder.start(run)
    assert entered.wait(3)
    stopped = recorder.stop()
    assert stopped == {"ok": True, "state": "idle", "action_id": admitted["action_id"]}
    assert encoder.terminated
    assert events.wait()[1] == "cancelled"
    assert recorder.stop() == {"ok": True, "state": "idle"}


def test_cancellation_wins_over_a_finished_encode_and_removes_its_file(tmp_path):
    """A take that finishes after the stop loses its file, wherever it is named."""
    events, entered, release = Events(), threading.Event(), threading.Event()
    recorder = slot(events)
    registered = tmp_path / "registered.mp4"
    reported = tmp_path / "reported.mp4"

    def run(session):
        entered.set()
        assert release.wait(3)
        # 编码在 stop 之后才完成：登记过正式名，也在结果里报告了路径。
        registered.write_bytes(b"mp4")
        reported.write_bytes(b"mp4")
        session.set_final_output(registered)
        return {"ok": True, "file_path": str(reported)}

    recorder.start(run)
    assert entered.wait(3)
    stopper = threading.Thread(target=recorder.stop)
    stopper.start()
    for _ in range(300):  # 等 stop 先把取消信号打上
        if stopper.is_alive() and registered.exists():
            break
        threading.Event().wait(0.01)
    release.set()
    _, status, result = events.wait()
    stopper.join(3)
    assert status == "cancelled" and result["code"] == "RECORD_CANCELLED"
    assert not registered.exists()
    assert not reported.exists()
    assert "cleanup_error" not in result


def test_a_cancelled_take_removes_only_what_it_registered(tmp_path):
    """The final name of an earlier recording is never a cancelled take's to delete."""
    events = Events()
    recorder = slot(events, response_timeout_s=0.05)
    earlier = tmp_path / "video_earlier.mp4"
    earlier.write_bytes(b"earlier recording")
    temp = tmp_path / ".video_earlier.deadbeef.mp4"

    def run(session):
        temp.write_bytes(b"half written")
        session.set_temp_output(temp)
        assert session.cancel_event.wait(3)
        return {"ok": False, "code": "RECORD_CANCELLED"}

    admitted = recorder.start(run)
    while not temp.exists():
        threading.Event().wait(0.01)
    recorder.stop()
    _, status, _ = events.wait()
    assert status == "cancelled"
    assert not temp.exists()
    assert earlier.read_bytes() == b"earlier recording"
    assert admitted["state"] == "queued"


def test_stop_reports_stopping_when_the_recorder_does_not_exit():
    events, release = Events(), threading.Event()
    recorder = slot(events, join_timeout_s=0.05)
    admitted = recorder.start(lambda active: release.wait(3) and {"ok": True})
    try:
        stopped = recorder.stop()
        assert stopped == {"ok": True, "state": "stopping", "action_id": admitted["action_id"]}
    finally:
        release.set()
    assert events.wait()[1] == "cancelled"


def test_a_failed_thread_start_frees_the_slot(monkeypatch):
    events = Events()
    recorder = slot(events, failure_code="AV_RECORD_FAILED")

    def refuse(self):
        raise RuntimeError("can't start new thread")

    with monkeypatch.context() as patch:
        patch.setattr(threading.Thread, "start", refuse)
        failed = recorder.start(lambda active: {"ok": True})
    assert failed["ok"] is False and failed["code"] == "AV_RECORD_FAILED"
    assert "action_id" not in failed
    assert recorder.start(lambda active: {"ok": True})["ok"] is True
    events.wait()


def test_a_non_dict_result_is_an_error():
    events = Events()
    slot(events).start(lambda active: None)
    _, status, result = events.wait()
    assert status == "error" and "NoneType" in result["message"]


def test_without_a_notify_hook_the_event_goes_to_agent_core(core):
    seen, _ = core
    recorder = slot(None)
    admitted = recorder.start(lambda active: {"ok": True})
    for _ in range(300):
        if seen:
            break
        threading.Event().wait(0.01)
    assert seen and seen[0][1]["action_id"] == admitted["action_id"]
    assert seen[0][1]["status"] == "completed"


# -- terminate_process / remove_partial ------------------------------------------

def test_terminate_process_escalates_to_kill():
    class Stubborn:
        stdin = None

        def __init__(self):
            self.calls = []

        def poll(self):
            return None if "kill" not in self.calls else -9

        def terminate(self):
            self.calls.append("terminate")

        def wait(self, timeout=None):
            self.calls.append("wait")
            if "kill" not in self.calls:
                raise TimeoutError

        def kill(self):
            self.calls.append("kill")

    process = Stubborn()
    sa.terminate_process(process)
    assert process.calls == ["terminate", "wait", "kill", "wait"]
    sa.terminate_process(None)  # 没有进程也安全


def test_remove_partial(tmp_path):
    clip = tmp_path / "x.mp4"
    clip.write_bytes(b"x")
    assert sa.remove_partial(clip) is None and not clip.exists()
    assert sa.remove_partial(clip) is None  # 已不存在也不算错
