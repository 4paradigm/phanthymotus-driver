"""screen_http: HTTP/SSE/MJPEG/Range-media/launcher routes on phanthy/office port 15750.

Subclasses `common.vendor_runtime.make_handler` without touching `common/`:
  - POST /file/upload               (via common.file_intake.serve_upload, up to 150 MB)
  - POST /screen/agent/register     (PC standby agent registration)
  - GET  /screen/agent/poll         (25s long-poll; 200s suppressed from access log)
  - POST /screen/agent/status       (browser opened / closed / error reports)
  - POST /screen/agent/unregister   (best-effort agent shutdown)
  - GET  /screen                    (serves screen/stage.html)
  - GET  /screen/events             (SSE stream gated by display_token)
  - GET  /screen/stream.mjpeg       (live MJPEG from RosStreamRelay, gated by display_token)
  - GET  /screen/media/{media_id}   (Range/206 image & video streaming with CSP sandbox)
  - GET  /screen/agent.ps1          (PowerShell PC standby agent)
  - GET  /screen/agent.py           (Python PC standby agent)
  - GET  /screen/agent.bat          (Base64 -EncodedCommand Windows launcher w/ SHA-256 verify)
  - GET  /screen/agent.sh           (POSIX shell launcher w/ SHA-256 verify)
"""

from __future__ import annotations

import base64
import hashlib
import json
import pathlib
import queue
import re
from typing import Callable
from urllib.parse import parse_qs, urlparse

from common import file_intake
from common.vendor_runtime import DriverBundle, make_handler
from remote_screen import AGENT_POLL_DEFAULT_S, MAX_VIDEO_BYTES, RemoteScreenPlugin

_OFFICE_DIR = pathlib.Path(__file__).resolve().parent
_SCREEN_DIR = _OFFICE_DIR / "screen"
_STAGE_HTML = _SCREEN_DIR / "stage.html"
_AGENT_PS1 = _SCREEN_DIR / "screen_agent.ps1"
_AGENT_PY = _SCREEN_DIR / "screen_agent.py"

_HOST_RE = re.compile(r"^[A-Za-z0-9.\-:\[\]]+$")
_RANGE_RE = re.compile(r"^bytes=(\d*)-(\d*)$")
_LOG_TOKEN_RE = re.compile(r"(token=)[^&\s\"']+")
_MAX_AGENT_JSON_BYTES = 64 * 1024
_STREAM_CHUNK_BYTES = 64 * 1024
_MEDIA_CSP = "default-src 'none'; img-src 'self'; media-src 'self'; sandbox"


def validate_host_header(raw_host: str) -> str:
    """Strictly validate HTTP Host header before embedding in generated launchers."""
    host = (raw_host or "").strip()
    if not host or len(host) > 255 or not _HOST_RE.fullmatch(host):
        return ""
    return host


def _sha256_file(path: pathlib.Path) -> str:
    if not path.is_file():
        return ""
    return hashlib.sha256(path.read_bytes()).hexdigest().lower()


def build_agent_bat(host: str, agent_ps1_sha256: str) -> bytes:
    """Generate a UTF-16LE Base64 `-EncodedCommand` Windows `.bat` launcher.

    Zero raw user/host strings are interpolated into `cmd.exe` or PowerShell code;
    config travels as UTF-8 Base64 JSON decoded via `ConvertFrom-Json`.
    """
    cfg_json = json.dumps(
        {
            "server": f"http://{host}",
            "agentSha256": agent_ps1_sha256.lower(),
        },
        separators=(",", ":"),
        ensure_ascii=True,
    )
    cfg_b64 = base64.b64encode(cfg_json.encode("utf-8")).decode("ascii")

    ps_script = (
        "$ErrorActionPreference='Stop';"
        f"$c=[Text.Encoding]::UTF8.GetString([Convert]::FromBase64String('{cfg_b64}'))|ConvertFrom-Json;"
        "$u=$c.server.TrimEnd('/')+'/screen/agent.ps1';"
        "$p=Join-Path $env:TEMP 'motus_screen_agent.ps1';"
        "Invoke-WebRequest -Uri $u -OutFile $p -UseBasicParsing;"
        "$h=(Get-FileHash -Path $p -Algorithm SHA256).Hash.ToLowerInvariant();"
        "if($h -ne $c.agentSha256){Remove-Item -Force -ErrorAction SilentlyContinue $p;"
        "throw ('SHA256 mismatch: expected '+$c.agentSha256+', got '+$h)};"
        "& $p -Server $c.server"
    )
    encoded = base64.b64encode(ps_script.encode("utf-16le")).decode("ascii")
    bat_text = (
        "@echo off\r\n"
        "chcp 65001 >nul\r\n"
        f"powershell.exe -NoProfile -ExecutionPolicy Bypass -EncodedCommand {encoded}\r\n"
    )
    return bat_text.encode("utf-8")


def build_agent_sh(host: str, agent_py_sha256: str) -> bytes:
    """Generate a POSIX shell launcher that downloads, verifies SHA-256, and runs `screen_agent.py`."""
    sha = agent_py_sha256.lower()
    script = (
        "#!/usr/bin/env sh\n"
        "set -eu\n"
        f"SERVER='http://{host}'\n"
        f"EXPECTED_SHA='{sha}'\n"
        "TMP_SCRIPT=\"${TMPDIR:-/tmp}/motus_screen_agent.py\"\n"
        "URL=\"$SERVER/screen/agent.py\"\n"
        "if command -v curl >/dev/null 2>&1; then\n"
        "  curl -fsSL \"$URL\" -o \"$TMP_SCRIPT\"\n"
        "elif command -v python3 >/dev/null 2>&1; then\n"
        "  python3 -c \"import sys,urllib.request; urllib.request.urlretrieve(sys.argv[1], sys.argv[2])\" \"$URL\" \"$TMP_SCRIPT\"\n"
        "else\n"
        "  echo '[Motus] Error: curl or python3 is required.' >&2\n"
        "  exit 1\n"
        "fi\n"
        "if command -v sha256sum >/dev/null 2>&1; then\n"
        "  ACTUAL_SHA=$(sha256sum \"$TMP_SCRIPT\" | awk '{print $1}')\n"
        "elif command -v shasum >/dev/null 2>&1; then\n"
        "  ACTUAL_SHA=$(shasum -a 256 \"$TMP_SCRIPT\" | awk '{print $1}')\n"
        "else\n"
        "  ACTUAL_SHA=$(python3 -c \"import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],'rb').read()).hexdigest())\" \"$TMP_SCRIPT\")\n"
        "fi\n"
        "if [ \"$ACTUAL_SHA\" != \"$EXPECTED_SHA\" ]; then\n"
        "  rm -f \"$TMP_SCRIPT\"\n"
        "  echo \"[Motus] SHA256 mismatch: expected $EXPECTED_SHA, got $ACTUAL_SHA\" >&2\n"
        "  exit 1\n"
        "fi\n"
        "exec python3 \"$TMP_SCRIPT\" --server \"$SERVER\"\n"
    )
    return script.encode("utf-8")


def parse_byte_range(range_header: str, total_size: int) -> tuple[int, int] | None:
    """Parse single HTTP `Range: bytes=...` header. Returns `(start, end)` inclusive or `None` if invalid."""
    if total_size <= 0:
        return None
    m = _RANGE_RE.match((range_header or "").strip())
    if not m:
        return None
    start_s, end_s = m.group(1), m.group(2)
    if not start_s and not end_s:
        return None
    if not start_s:
        suffix = int(end_s)
        if suffix <= 0:
            return None
        start = max(0, total_size - suffix)
        end = total_size - 1
    else:
        start = int(start_s)
        if start >= total_size:
            return None
        end = min(total_size - 1, int(end_s)) if end_s else total_size - 1
        if end < start:
            return None
    return start, end


def make_office_handler(
    bundle_getter: Callable[[], DriverBundle],
    screen_plugin_getter: Callable[[], RemoteScreenPlugin],
    server_name: str,
    driver_id: str,
):
    BaseHandler = make_handler(bundle_getter, server_name, driver_id)

    class OfficeHandler(BaseHandler):
        def log_message(self, fmt, *args):
            msg = fmt % args
            if ('"POST /mcp' in msg or '"GET /screen/agent/poll' in msg) and " 200 " in msg:
                return
            msg = _LOG_TOKEN_RE.sub(r"\1***", msg)
            safe = msg.encode("unicode_escape").decode("ascii")[:200]
            print(f"[office] {self.address_string()} {safe}", flush=True)

        def _read_json_body(self) -> dict | None:
            try:
                length = int(self.headers.get("Content-Length", 0) or 0)
            except ValueError:
                return None
            if length < 0 or length > _MAX_AGENT_JSON_BYTES:
                return None
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8"))
                return data if isinstance(data, dict) else None
            except Exception:
                return None

        def _send_bytes(
            self,
            status: int,
            body: bytes,
            content_type: str,
            extra_headers: dict[str, str] | None = None,
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            for k, v in (extra_headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _serve_static_file(
            self,
            path: pathlib.Path,
            content_type: str,
            extra_headers: dict[str, str] | None = None,
        ) -> None:
            if not path.is_file():
                self.send_json(404, {"error": f"{path.name} not found"})
                return
            data = path.read_bytes()
            headers = {"Cache-Control": "no-store", **(extra_headers or {})}
            self._send_bytes(200, data, content_type, headers)

        def _serve_media(self, media_id: str) -> None:
            plugin = screen_plugin_getter()
            item = plugin.hub.get_media(media_id)
            if item is None:
                self.send_json(404, {"error": "media not found"})
                return

            if item.file_path is not None:
                if not item.file_path.is_file():
                    self.send_json(404, {"error": "media file not found"})
                    return
                total_size = item.file_path.stat().st_size
            elif item.data is not None:
                total_size = len(item.data)
            else:
                self.send_json(404, {"error": "media empty"})
                return

            range_hdr = self.headers.get("Range")
            base_headers = {
                "Accept-Ranges": "bytes",
                "Cache-Control": "no-store",
                "X-Content-Type-Options": "nosniff",
                "Content-Security-Policy": _MEDIA_CSP,
            }

            if range_hdr:
                byte_range = parse_byte_range(range_hdr, total_size)
                if byte_range is None:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{total_size}")
                    for k, v in base_headers.items():
                        self.send_header(k, v)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                start, end = byte_range
                length = end - start + 1
                self.send_response(206)
                self.send_header("Content-Type", item.content_type)
                self.send_header("Content-Range", f"bytes {start}-{end}/{total_size}")
                self.send_header("Content-Length", str(length))
                for k, v in base_headers.items():
                    self.send_header(k, v)
                self.end_headers()
            else:
                start, end = 0, total_size - 1
                length = total_size
                self.send_response(200)
                self.send_header("Content-Type", item.content_type)
                self.send_header("Content-Length", str(length))
                for k, v in base_headers.items():
                    self.send_header(k, v)
                self.end_headers()

            try:
                if item.file_path is not None:
                    remaining = length
                    with item.file_path.open("rb") as fh:
                        fh.seek(start)
                        while remaining > 0:
                            chunk = fh.read(min(_STREAM_CHUNK_BYTES, remaining))
                            if not chunk:
                                break
                            self.wfile.write(chunk)
                            remaining -= len(chunk)
                elif item.data is not None:
                    self.wfile.write(item.data[start : end + 1])
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _serve_sse(self, screen_id: str, token: str) -> None:
            plugin = screen_plugin_getter()
            entry, q, hello = plugin.hub.attach_sse(screen_id, token)
            if entry is None or q is None or hello is None:
                self.send_json(401, {"ok": False, "error": "unauthorized"})
                return

            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache, no-store")
            self.send_header("Connection", "keep-alive")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()

            try:
                line = f"data: {json.dumps(hello, ensure_ascii=False)}\n\n".encode("utf-8")
                self.wfile.write(line)
                self.wfile.flush()

                while True:
                    try:
                        event = q.get(timeout=15.0)
                        payload = f"data: {json.dumps(event, ensure_ascii=False)}\n\n".encode("utf-8")
                        self.wfile.write(payload)
                        self.wfile.flush()
                        if event.get("type") == "disconnected":
                            break
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                plugin.hub.detach_sse(entry, q)

        def _serve_mjpeg(self, screen_id: str, token: str) -> None:
            plugin = screen_plugin_getter()
            entry = plugin.hub.verify_display_token(screen_id, token)
            if entry is None:
                self.send_json(401, {"ok": False, "error": "unauthorized"})
                return

            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()

            last_seq = 0
            try:
                while True:
                    if entry.state != "connected" or entry.display_token != token:
                        break
                    scene = entry.current_scene or {}
                    if scene.get("kind") != "stream" or scene.get("stream_format") != "image/jpeg":
                        break
                    seq, frame = plugin.relay.wait_next_jpeg(last_seq, timeout_s=1.0)
                    if frame is not None and seq != last_seq:
                        last_seq = seq
                        part = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                            + frame
                            + b"\r\n"
                        )
                        self.wfile.write(part)
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            # MUST run before reading body or path checks (see common/file_intake.py)
            if file_intake.serve_upload(self, max_bytes=MAX_VIDEO_BYTES):
                return

            path = urlparse(self.path).path
            if path in ("/screen/agent/register", "/screen/agent/status", "/screen/agent/unregister"):
                body = self._read_json_body()
                if body is None:
                    self.send_json(400, {"ok": False, "error": "invalid_json"})
                    return
                plugin = screen_plugin_getter()
                if path == "/screen/agent/register":
                    res = plugin.hub.register_pc_agent(
                        name=str(body.get("name") or ""),
                        screen_id=str(body.get("screen_id") or ""),
                        code=str(body.get("code") or ""),
                        platform=str(body.get("platform") or ""),
                        browser=str(body.get("browser") or ""),
                    )
                    self.send_json(401 if res.get("error") == "invalid_pair_code" else 200, res)
                    return
                if path == "/screen/agent/status":
                    res = plugin.hub.report_pc_agent_status(
                        str(body.get("screen_id") or ""),
                        str(body.get("token") or ""),
                        status=str(body.get("status") or ""),
                        error=str(body.get("error") or ""),
                        browser=str(body.get("browser") or ""),
                    )
                    self.send_json(401 if res.get("error") == "unauthorized" else 200, res)
                    return
                if path == "/screen/agent/unregister":
                    res = plugin.hub.unregister_pc_agent(
                        str(body.get("screen_id") or ""),
                        str(body.get("token") or ""),
                    )
                    self.send_json(401 if res.get("error") == "unauthorized" else 200, res)
                    return

            super().do_POST()

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path == "/screen/agent/poll":
                screen_id = (qs.get("screen_id") or [""])[0]
                token = (qs.get("token") or [""])[0]
                raw_timeout = (qs.get("timeout") or [str(AGENT_POLL_DEFAULT_S)])[0]
                try:
                    timeout_s = float(raw_timeout)
                except ValueError:
                    timeout_s = AGENT_POLL_DEFAULT_S
                res = screen_plugin_getter().hub.poll_pc_agent(screen_id, token, timeout_s=timeout_s)
                self.send_json(401 if res.get("error") == "unauthorized" else 200, res)
                return

            if path == "/screen":
                self._serve_static_file(_STAGE_HTML, "text/html; charset=utf-8")
                return

            if path == "/screen/events":
                screen_id = (qs.get("screen_id") or [""])[0]
                token = (qs.get("token") or [""])[0]
                self._serve_sse(screen_id, token)
                return

            if path == "/screen/stream.mjpeg":
                screen_id = (qs.get("screen_id") or [""])[0]
                token = (qs.get("token") or [""])[0]
                self._serve_mjpeg(screen_id, token)
                return

            if path.startswith("/screen/media/"):
                media_id = path[len("/screen/media/"):].strip("/")
                if not media_id or "/" in media_id:
                    self.send_json(404, {"error": "media not found"})
                    return
                self._serve_media(media_id)
                return

            if path == "/screen/agent.ps1":
                self._serve_static_file(
                    _AGENT_PS1,
                    "text/plain; charset=utf-8",
                    {"Content-Disposition": 'attachment; filename="motus_screen_agent.ps1"'},
                )
                return

            if path == "/screen/agent.py":
                self._serve_static_file(
                    _AGENT_PY,
                    "text/x-python; charset=utf-8",
                    {"Content-Disposition": 'attachment; filename="motus_screen_agent.py"'},
                )
                return

            if path == "/screen/agent.bat":
                host = validate_host_header(self.headers.get("Host", ""))
                if not host:
                    self.send_json(400, {"error": "invalid Host header"})
                    return
                sha = _sha256_file(_AGENT_PS1)
                if not sha:
                    self.send_json(404, {"error": "screen_agent.ps1 not found"})
                    return
                bat_bytes = build_agent_bat(host, sha)
                self._send_bytes(
                    200,
                    bat_bytes,
                    "application/x-bat; charset=utf-8",
                    {
                        "Content-Disposition": 'attachment; filename="motus_screen_agent.bat"',
                        "Cache-Control": "no-store",
                    },
                )
                return

            if path == "/screen/agent.sh":
                host = validate_host_header(self.headers.get("Host", ""))
                if not host:
                    self.send_json(400, {"error": "invalid Host header"})
                    return
                sha = _sha256_file(_AGENT_PY)
                if not sha:
                    self.send_json(404, {"error": "screen_agent.py not found"})
                    return
                sh_bytes = build_agent_sh(host, sha)
                self._send_bytes(
                    200,
                    sh_bytes,
                    "text/x-shellscript; charset=utf-8",
                    {
                        "Content-Disposition": 'attachment; filename="motus_screen_agent.sh"',
                        "Cache-Control": "no-store",
                    },
                )
                return

            super().do_GET()

    return OfficeHandler
