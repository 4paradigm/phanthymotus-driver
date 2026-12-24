#!/usr/bin/env python3
"""
Motus Remote Screen — Zero-dependency PC Standby Agent (Windows / macOS / Linux).

Runs quietly in the background on a user's PC with zero third-party packages,
no admin privileges, and no SSH. While in standby the desktop remains untouched.
When the robot casts to this screen, the agent launches an isolated fullscreen
browser window (--kiosk with a dedicated temporary --user-data-dir). When the
robot disconnects or the agent exits (Ctrl+C / SIGTERM), ONLY that browser window
and its temporary profile directory are closed and cleaned up.

Supports optional user-level boot autostart (Windows HKCU Run / macOS LaunchAgent /
Linux XDG autostart) with persistent config.json so every reboot re-registers
using the exact same screen_id already paired on the robot.

TLS security model:
- Plain LAN HTTP (default on phanthy/office port 15750) or HTTPS.
- Strict system CA verification is enabled by default on HTTPS.
- Pass `--cert-sha256 <64-hex>` to pin a self-signed leaf cert DER SHA-256
  (fail-closed before any HTTP bytes are sent), and optionally `--spki-sha256 <base64>`
  for browser `--ignore-certificate-errors-spki-list`.
- `--insecure` is an explicit opt-in switch (default False) for trusted-LAN debugging.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import hmac
import http.client
import json
import os
import pathlib
import platform
import plistlib
import re
import shutil
import signal
import socket
import secrets
import ssl
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any, Dict, List, Optional, Tuple

POLL_TIMEOUT_S = 25
HTTP_TIMEOUT_S = 10
POLL_HTTP_TIMEOUT_S = POLL_TIMEOUT_S + 10
UNREGISTER_TIMEOUT_S = 3
BACKOFF_MIN_S = 1.0
BACKOFF_MAX_S = 15.0

NO_BROWSER_ERROR = "未找到 Edge 或 Chrome 浏览器"
WINDOWS_RUN_REG_PATH = r"Software\Microsoft\Windows\CurrentVersion\Run"
WINDOWS_RUN_VALUE_NAME = "MotusRemoteScreen"
MACOS_LAUNCH_AGENT_LABEL = "com.phanthy.motus-screen"
LINUX_DESKTOP_FILENAME = "motus-screen.desktop"

_HEX64_RE = re.compile(r"^[0-9a-f]{64}$")
_SPKI_B64_RE = re.compile(r"^[A-Za-z0-9+/]{43}=$")


def _log(msg: str) -> None:
    ts = time.strftime("%H:%M:%S")
    print(f"[{ts}] [屏幕代理] {msg}", flush=True)


_PAIR_CODE_ALPHABET = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"  # no 0/O or 1/I


def generate_pair_code() -> str:
    """Random code this PC displays for the operator to type into the card settings."""
    chars = "".join(secrets.choice(_PAIR_CODE_ALPHABET) for _ in range(8))
    return f"{chars[:4]}-{chars[4:]}"


def normalize_cert_sha256(raw: str) -> str:
    """Normalize a 64-hex SHA-256 fingerprint (stripping whitespace and colons)."""
    cleaned = re.sub(r"[\s:]+", "", (raw or "").strip()).lower()
    if not cleaned:
        return ""
    if not _HEX64_RE.match(cleaned):
        raise ValueError("无效的 --cert-sha256 指纹：必须为 64 位十六进制 SHA-256")
    return cleaned


def normalize_spki_sha256(raw: str) -> str:
    """Validate a standard Base64 SHA-256 SPKI hash (32 decoded bytes)."""
    cleaned = (raw or "").strip()
    if not cleaned:
        return ""
    if not _SPKI_B64_RE.match(cleaned):
        raise ValueError("无效的 --spki-sha256 指纹：必须为标准 Base64 编码的 32 字节 SHA-256")
    try:
        decoded = base64.b64decode(cleaned, validate=True)
    except Exception as exc:
        raise ValueError(f"无效的 --spki-sha256 Base64 编码: {exc}") from exc
    if len(decoded) != 32:
        raise ValueError("无效的 --spki-sha256 指纹：解码长度必须为 32 字节")
    return cleaned


def detect_platform() -> str:
    sys_name = platform.system().lower()
    if sys_name.startswith("win"):
        return "windows"
    if sys_name == "darwin":
        return "darwin"
    return "linux"


def default_install_dir(plat: Optional[str] = None) -> pathlib.Path:
    target = plat or detect_platform()
    if target == "windows":
        base = os.environ.get("LOCALAPPDATA") or os.path.join(os.path.expanduser("~"), "AppData", "Local")
        return pathlib.Path(base) / "MotusRemoteScreen"
    return pathlib.Path(os.path.expanduser("~")) / ".local" / "share" / "motus-remote-screen"


def default_config_path(install_dir: Optional[pathlib.Path] = None) -> pathlib.Path:
    root = install_dir or default_install_dir()
    return root / "config.json"


def load_config_file(path: pathlib.Path) -> Dict[str, Any]:
    if not path.is_file():
        return {}
    raw = path.read_text(encoding="utf-8")
    data = json.loads(raw) if raw.strip() else {}
    return data if isinstance(data, dict) else {}


def save_config_file(path: pathlib.Path, config_data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "server": str(config_data.get("server") or "").strip().rstrip("/"),
        "name": str(config_data.get("name") or "").strip(),
        "screen_id": str(config_data.get("screen_id") or "").strip(),
        "code": str(config_data.get("code") or "").strip(),
        "browser": str(config_data.get("browser") or "").strip(),
        "cert_sha256": str(config_data.get("cert_sha256") or "").strip(),
        "spki_sha256": str(config_data.get("spki_sha256") or "").strip(),
        "insecure": bool(config_data.get("insecure", False)),
    }
    tmp_path = path.with_suffix(".json.tmp")
    tmp_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    try:
        os.chmod(str(tmp_path), 0o600)  # holds the pair code
    except OSError:
        pass
    os.replace(str(tmp_path), str(path))


def _resolve_windows_pythonw(python_exe: str) -> str:
    py_path = pathlib.Path(python_exe)
    if py_path.name.lower() == "python.exe":
        candidate = py_path.with_name("pythonw.exe")
        if candidate.is_file():
            return str(candidate)
    return python_exe


def _escape_desktop_exec_arg(arg: str) -> str:
    escaped = arg.replace("\\", "\\\\").replace('"', '\\"').replace("$", "\\$").replace("`", "\\`")
    return f'"{escaped}"'


def _stop_pid_file(pid_file: pathlib.Path) -> None:
    if not pid_file.is_file():
        return
    try:
        pid = int(pid_file.read_text(encoding="utf-8").strip())
    except Exception:
        return
    if pid <= 0 or pid == os.getpid():
        return
    try:
        if os.name == "nt":
            creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            out = subprocess.run(
                ["tasklist", "/FI", f"PID eq {pid}", "/FO", "CSV", "/NH"],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
                creationflags=creationflags,
            )
            line = (out.stdout or "").lower()
            if any(proc in line for proc in ("python", "powershell", "pwsh")):
                subprocess.run(
                    ["taskkill", "/PID", str(pid), "/T", "/F"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                    check=False,
                    creationflags=creationflags,
                )
        else:
            os.kill(pid, signal.SIGTERM)
    except Exception:
        pass
    try:
        pid_file.unlink()
    except OSError:
        pass


def _write_pid_file(pid_file: pathlib.Path) -> None:
    try:
        pid_file.parent.mkdir(parents=True, exist_ok=True)
        pid_file.write_text(str(os.getpid()), encoding="utf-8")
    except OSError:
        pass


def _clear_own_pid_file(pid_file: pathlib.Path) -> None:
    try:
        if pid_file.is_file() and pid_file.read_text(encoding="utf-8").strip() == str(os.getpid()):
            pid_file.unlink()
    except OSError:
        pass


def install_autostart(
    config_data: Dict[str, Any],
    *,
    source_script: Optional[pathlib.Path] = None,
    install_dir: Optional[pathlib.Path] = None,
    plat: Optional[str] = None,
    autostart_dir: Optional[pathlib.Path] = None,
    python_exe: Optional[str] = None,
    register_windows_run: bool = True,
    load_launchctl: bool = True,
) -> Dict[str, Any]:
    """Copy script + config.json to user install dir and register user-level boot autostart (zero admin)."""
    target_plat = plat or detect_platform()
    target_dir = pathlib.Path(install_dir) if install_dir is not None else default_install_dir(target_plat)
    target_dir.mkdir(parents=True, exist_ok=True)

    src = pathlib.Path(source_script) if source_script is not None else pathlib.Path(__file__).resolve()
    installed_script = target_dir / "screen_agent.py"
    if src.is_file():
        try:
            same = installed_script.exists() and os.path.samefile(str(src), str(installed_script))
        except OSError:
            same = str(src.resolve()) == str(installed_script.resolve())
        if not same:
            shutil.copy2(str(src), str(installed_script))

    cfg_path = target_dir / "config.json"
    save_config_file(cfg_path, config_data)

    py_bin = python_exe or sys.executable
    autostart_artifact = ""
    launchctl_loaded = False

    if target_plat == "windows":
        win_py = _resolve_windows_pythonw(py_bin)
        cmd_line = f'"{win_py}" "{installed_script}" --config "{cfg_path}" --background'
        autostart_artifact = f"HKCU\\{WINDOWS_RUN_REG_PATH}\\{WINDOWS_RUN_VALUE_NAME}"
        if register_windows_run:
            import winreg  # stdlib on Windows

            with winreg.CreateKey(winreg.HKEY_CURRENT_USER, WINDOWS_RUN_REG_PATH) as key:
                winreg.SetValueEx(key, WINDOWS_RUN_VALUE_NAME, 0, winreg.REG_SZ, cmd_line)
    elif target_plat == "darwin":
        launch_dir = (
            pathlib.Path(autostart_dir)
            if autostart_dir is not None
            else pathlib.Path(os.path.expanduser("~")) / "Library" / "LaunchAgents"
        )
        launch_dir.mkdir(parents=True, exist_ok=True)
        plist_path = launch_dir / f"{MACOS_LAUNCH_AGENT_LABEL}.plist"
        plist_obj = {
            "Label": MACOS_LAUNCH_AGENT_LABEL,
            "ProgramArguments": [
                py_bin,
                str(installed_script),
                "--config",
                str(cfg_path),
                "--background",
            ],
            "RunAtLoad": True,
            "KeepAlive": True,
            "StandardOutPath": str(target_dir / "agent.log"),
            "StandardErrorPath": str(target_dir / "agent.log"),
        }
        plist_path.write_bytes(plistlib.dumps(plist_obj, fmt=plistlib.FMT_XML))
        autostart_artifact = str(plist_path)
        if load_launchctl and shutil.which("launchctl"):
            try:
                subprocess.run(
                    ["launchctl", "unload", str(plist_path)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                    check=False,
                )
                res = subprocess.run(
                    ["launchctl", "load", str(plist_path)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                    check=False,
                )
                launchctl_loaded = res.returncode == 0
            except Exception:
                launchctl_loaded = False
    else:
        xdg_dir = (
            pathlib.Path(autostart_dir)
            if autostart_dir is not None
            else pathlib.Path(os.path.expanduser("~")) / ".config" / "autostart"
        )
        xdg_dir.mkdir(parents=True, exist_ok=True)
        desktop_path = xdg_dir / LINUX_DESKTOP_FILENAME
        exec_line = " ".join([
            _escape_desktop_exec_arg(py_bin),
            _escape_desktop_exec_arg(str(installed_script)),
            "--config",
            _escape_desktop_exec_arg(str(cfg_path)),
            "--background",
        ])
        desktop_content = (
            "[Desktop Entry]\n"
            "Type=Application\n"
            "Name=Motus Remote Screen Agent\n"
            "Comment=Background standby agent for Motus Remote Screen\n"
            f"Exec={exec_line}\n"
            "Terminal=false\n"
            "Hidden=false\n"
            "X-GNOME-Autostart-enabled=true\n"
        )
        desktop_path.write_text(desktop_content, encoding="utf-8")
        autostart_artifact = str(desktop_path)

    return {
        "install_dir": str(target_dir),
        "installed_script": str(installed_script),
        "config_path": str(cfg_path),
        "autostart_artifact": autostart_artifact,
        "launchctl_loaded": launchctl_loaded,
    }


def uninstall_autostart(
    *,
    install_dir: Optional[pathlib.Path] = None,
    plat: Optional[str] = None,
    autostart_dir: Optional[pathlib.Path] = None,
    unregister_windows_run: bool = True,
    unload_launchctl: bool = True,
) -> Dict[str, Any]:
    """Remove boot autostart entry and local install directory (zero admin)."""
    target_plat = plat or detect_platform()
    target_dir = pathlib.Path(install_dir) if install_dir is not None else default_install_dir(target_plat)
    removed: List[str] = []

    _stop_pid_file(target_dir / "agent.pid")

    if target_plat == "windows":
        if unregister_windows_run:
            try:
                import winreg  # stdlib on Windows

                with winreg.OpenKey(winreg.HKEY_CURRENT_USER, WINDOWS_RUN_REG_PATH, 0, winreg.KEY_SET_VALUE) as key:
                    try:
                        winreg.DeleteValue(key, WINDOWS_RUN_VALUE_NAME)
                        removed.append(f"HKCU\\{WINDOWS_RUN_REG_PATH}\\{WINDOWS_RUN_VALUE_NAME}")
                    except FileNotFoundError:
                        pass
            except OSError:
                pass
    elif target_plat == "darwin":
        launch_dir = (
            pathlib.Path(autostart_dir)
            if autostart_dir is not None
            else pathlib.Path(os.path.expanduser("~")) / "Library" / "LaunchAgents"
        )
        plist_path = launch_dir / f"{MACOS_LAUNCH_AGENT_LABEL}.plist"
        if plist_path.is_file():
            if unload_launchctl and shutil.which("launchctl"):
                try:
                    subprocess.run(
                        ["launchctl", "unload", str(plist_path)],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=5,
                        check=False,
                    )
                except Exception:
                    pass
            try:
                plist_path.unlink()
                removed.append(str(plist_path))
            except OSError:
                pass
    else:
        xdg_dir = (
            pathlib.Path(autostart_dir)
            if autostart_dir is not None
            else pathlib.Path(os.path.expanduser("~")) / ".config" / "autostart"
        )
        desktop_path = xdg_dir / LINUX_DESKTOP_FILENAME
        if desktop_path.is_file():
            try:
                desktop_path.unlink()
                removed.append(str(desktop_path))
            except OSError:
                pass

    if target_dir.exists():
        _remove_dir_with_retries(str(target_dir), retries=4, delay_s=0.15)
        if not target_dir.exists():
            removed.append(str(target_dir))

    return {"ok": True, "removed": removed, "install_dir": str(target_dir)}


def spawn_background_agent(installed_script: pathlib.Path, config_path: pathlib.Path) -> Optional[int]:
    """Launch a detached silent background instance using the installed script and config.json."""
    plat = detect_platform()
    _stop_pid_file(installed_script.parent / "agent.pid")

    if plat == "windows":
        py_bin = _resolve_windows_pythonw(sys.executable)
        cmd = [py_bin, str(installed_script), "--config", str(config_path), "--background"]
        flags = (
            getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
            | getattr(subprocess, "DETACHED_PROCESS", 0)
            | getattr(subprocess, "CREATE_NO_WINDOW", 0)
        )
        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            creationflags=flags,
            close_fds=True,
        )
        return proc.pid

    log_path = installed_script.parent / "agent.log"
    log_file = open(log_path, "ab")
    try:
        proc = subprocess.Popen(
            [sys.executable, str(installed_script), "--config", str(config_path), "--background"],
            stdin=subprocess.DEVNULL,
            stdout=log_file,
            stderr=log_file,
            start_new_session=True,
            close_fds=True,
        )
        return proc.pid
    finally:
        log_file.close()


def _infer_browser_name(browser_path: str) -> str:
    lowered = pathlib.Path(browser_path).name.lower()
    if "edge" in lowered:
        return "msedge"
    if "chromium" in lowered:
        return "chromium"
    if "chrome" in lowered:
        return "chrome"
    stem = pathlib.Path(browser_path).stem.strip()
    return (stem or "browser")[:32]


def find_browser(explicit_path: str = "") -> Tuple[Optional[str], str]:
    """Discover Microsoft Edge, Google Chrome, or Chromium across OSes."""
    explicit = (explicit_path or "").strip()
    if explicit:
        expanded = os.path.expanduser(os.path.expandvars(explicit))
        if os.path.isfile(expanded):
            return expanded, _infer_browser_name(expanded)
        found = shutil.which(expanded)
        if found:
            return found, _infer_browser_name(found)
        return None, ""

    plat = detect_platform()
    candidates: List[str] = []

    if plat == "windows":
        env_dirs = [
            os.environ.get("ProgramFiles", r"C:\Program Files"),
            os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"),
            os.environ.get("LocalAppData", ""),
        ]
        rel_paths = [
            os.path.join("Microsoft", "Edge", "Application", "msedge.exe"),
            os.path.join("Google", "Chrome", "Application", "chrome.exe"),
        ]
        for rel in rel_paths:
            for base in env_dirs:
                if base:
                    candidates.append(os.path.join(base, rel))
        which_names = ["msedge", "chrome", "chromium"]
    elif plat == "darwin":
        home = os.path.expanduser("~")
        candidates.extend([
            "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            "/Applications/Chromium.app/Contents/MacOS/Chromium",
            os.path.join(home, "Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"),
            os.path.join(home, "Applications/Google Chrome.app/Contents/MacOS/Google Chrome"),
            os.path.join(home, "Applications/Chromium.app/Contents/MacOS/Chromium"),
        ])
        which_names = ["microsoft-edge", "google-chrome", "chromium"]
    else:
        candidates.extend([
            "/usr/bin/google-chrome",
            "/usr/bin/google-chrome-stable",
            "/usr/bin/chromium",
            "/usr/bin/chromium-browser",
            "/usr/bin/microsoft-edge",
            "/usr/bin/microsoft-edge-stable",
            "/snap/bin/chromium",
        ])
        which_names = [
            "google-chrome",
            "google-chrome-stable",
            "chromium",
            "chromium-browser",
            "microsoft-edge",
            "microsoft-edge-stable",
        ]

    for path in candidates:
        if path and os.path.isfile(path):
            return path, _infer_browser_name(path)

    for name in which_names:
        found = shutil.which(name)
        if found:
            return found, _infer_browser_name(found)

    return None, ""


class PinnedHTTPSConnection(http.client.HTTPSConnection):
    """HTTPSConnection that verifies peer leaf cert DER SHA-256 before sending any HTTP bytes."""

    def __init__(self, host: str, *args: Any, pinned_sha256: str, **kwargs: Any) -> None:
        self._pinned_sha256 = pinned_sha256
        super().__init__(host, *args, **kwargs)

    def connect(self) -> None:
        super().connect()
        sock = self.sock
        if sock is None:
            raise ssl.SSLCertVerificationError("TLS socket not established")
        try:
            der_cert = sock.getpeercert(binary_form=True)
        except Exception as exc:
            self.close()
            raise ssl.SSLCertVerificationError(f"无法读取对端 TLS 证书: {exc}") from exc
        if not der_cert:
            self.close()
            raise ssl.SSLCertVerificationError("对端未提供 TLS 证书")
        actual = hashlib.sha256(der_cert).hexdigest().lower()
        if not hmac.compare_digest(actual, self._pinned_sha256):
            self.close()
            raise ssl.SSLCertVerificationError(
                f"TLS 证书指纹不匹配: 期望 {self._pinned_sha256}, 实际 {actual}"
            )


class PinnedHTTPSHandler(urllib.request.HTTPSHandler):
    """urllib HTTPSHandler enforcing leaf-certificate DER SHA-256 pinning."""

    def __init__(self, pinned_sha256: str, context: ssl.SSLContext) -> None:
        super().__init__(context=context)
        self._pinned_sha256 = pinned_sha256

    def https_open(self, req: urllib.request.Request) -> Any:
        pinned = self._pinned_sha256

        def _conn_factory(host: str, **kwargs: Any) -> PinnedHTTPSConnection:
            return PinnedHTTPSConnection(host, pinned_sha256=pinned, **kwargs)

        return self.do_open(_conn_factory, req, context=self._context)


def build_https_opener(cert_sha256: str = "", insecure: bool = False) -> urllib.request.OpenerDirector:
    """Build a urllib OpenerDirector honoring strict TLS (default), SHA-256 pin, or explicit insecure."""
    if cert_sha256:
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        return urllib.request.build_opener(PinnedHTTPSHandler(cert_sha256, context=ctx))

    if insecure:
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        return urllib.request.build_opener(urllib.request.HTTPSHandler(context=ctx))

    return urllib.request.build_opener(urllib.request.HTTPSHandler(context=ssl.create_default_context()))


def _remove_dir_with_retries(path: str, retries: int = 8, delay_s: float = 0.25) -> None:
    if not path or not os.path.exists(path):
        return
    for attempt in range(retries):
        try:
            shutil.rmtree(path)
            return
        except OSError:
            if attempt + 1 < retries:
                time.sleep(delay_s)
    shutil.rmtree(path, ignore_errors=True)


class HttpError(Exception):
    def __init__(self, status: int, body: Dict[str, Any], message: str) -> None:
        super().__init__(message)
        self.status = status
        self.body = body


class IsolatedBrowser:
    """Manages a single isolated-profile fullscreen browser process."""

    def __init__(
        self,
        explicit_browser: str = "",
        spki_sha256: str = "",
        insecure: bool = False,
    ) -> None:
        self._explicit_browser = explicit_browser
        self._spki_sha256 = spki_sha256
        self._insecure = bool(insecure)
        self._proc: Optional[subprocess.Popen] = None
        self._profile_dir: Optional[str] = None
        self._browser_name: str = ""

    @property
    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    @property
    def browser_name(self) -> str:
        return self._browser_name

    def build_launch_args(self, browser_path: str, profile_dir: str, server_url: str, path: str) -> List[str]:
        base = server_url.rstrip("/")
        rel = path if path.startswith("/") else f"/{path}"
        target_url = f"{base}{rel}"

        args = [
            browser_path,
            f"--user-data-dir={profile_dir}",
            "--kiosk",
            "--no-first-run",
            "--no-default-browser-check",
            "--disable-infobars",
            "--autoplay-policy=no-user-gesture-required",
        ]
        if base.lower().startswith("https://"):
            if self._spki_sha256:
                args.append(f"--ignore-certificate-errors-spki-list={self._spki_sha256}")
            elif self._insecure:
                args.append("--ignore-certificate-errors")
        args.append(target_url)
        return args

    def open(self, server_url: str, path: str) -> Tuple[bool, str, str]:
        """Launch isolated fullscreen browser window. Returns (ok, browser_name, error)."""
        self.close()

        browser_path, browser_name = find_browser(self._explicit_browser)
        if not browser_path:
            if self._explicit_browser:
                return False, "", f"指定的浏览器不存在: {self._explicit_browser}"
            return False, "", NO_BROWSER_ERROR

        profile_dir = tempfile.mkdtemp(prefix="motus_screen_")
        args = self.build_launch_args(browser_path, profile_dir, server_url, path)

        popen_kwargs: Dict[str, Any] = {
            "stdin": subprocess.DEVNULL,
            "stdout": subprocess.DEVNULL,
            "stderr": subprocess.DEVNULL,
        }
        if os.name == "nt":
            popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        else:
            popen_kwargs["start_new_session"] = True

        try:
            proc = subprocess.Popen(args, **popen_kwargs)
        except Exception as exc:
            _remove_dir_with_retries(profile_dir, retries=2, delay_s=0.1)
            return False, browser_name, f"启动浏览器失败: {exc}"

        self._proc = proc
        self._profile_dir = profile_dir
        self._browser_name = browser_name
        return True, browser_name, ""

    def check_exited(self) -> bool:
        """If a previously launched browser exited on its own, clean up and return True."""
        if self._proc is None:
            return False
        if self._proc.poll() is None:
            return False
        profile_dir = self._profile_dir
        self._proc = None
        self._profile_dir = None
        if profile_dir:
            _remove_dir_with_retries(profile_dir)
        return True

    def close(self) -> bool:
        """Terminate ONLY the browser process tree we spawned and remove its temp profile."""
        proc = self._proc
        profile_dir = self._profile_dir
        self._proc = None
        self._profile_dir = None

        had_proc = proc is not None
        if proc is not None:
            if proc.poll() is None:
                if os.name == "nt":
                    try:
                        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
                        subprocess.run(
                            ["taskkill", "/PID", str(proc.pid), "/T", "/F"],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            timeout=5,
                            check=False,
                            creationflags=creationflags,
                        )
                    except Exception:
                        try:
                            proc.terminate()
                        except Exception:
                            pass
                else:
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                    except Exception:
                        try:
                            proc.terminate()
                        except Exception:
                            pass
                    try:
                        proc.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(proc.pid, signal.SIGKILL)
                        except Exception:
                            try:
                                proc.kill()
                            except Exception:
                                pass
            try:
                proc.wait(timeout=3.0)
            except Exception:
                pass

        if profile_dir:
            _remove_dir_with_retries(profile_dir)

        return had_proc


class ScreenAgent:
    """Zero-dependency long-polling PC standby agent for phanthy/office remote_screen."""

    def __init__(
        self,
        *,
        server: str,
        name: str,
        code: str = "",
        screen_id: str = "",
        browser_path: str = "",
        cert_sha256: str = "",
        spki_sha256: str = "",
        insecure: bool = False,
        config_path: Optional[pathlib.Path] = None,
        pid_file: Optional[pathlib.Path] = None,
    ) -> None:
        self.server = server.strip().rstrip("/")
        self.name = (name or socket.gethostname() or "PC").strip()
        self._code_unsaved = not (code or "").strip()
        self.code = (code or "").strip() or generate_pair_code()
        self.screen_id = (screen_id or "").strip()
        self.explicit_browser = (browser_path or "").strip()
        self.cert_sha256 = normalize_cert_sha256(cert_sha256)
        self.spki_sha256 = normalize_spki_sha256(spki_sha256)
        self.insecure = bool(insecure)
        self.platform = detect_platform()
        self.agent_token = ""
        self._config_path = config_path
        self._pid_file = pid_file
        self._opener = build_https_opener(cert_sha256=self.cert_sha256, insecure=self.insecure)
        self._browser = IsolatedBrowser(
            explicit_browser=self.explicit_browser,
            spki_sha256=self.spki_sha256,
            insecure=self.insecure,
        )
        self._stop_requested = False

    def to_config_dict(self) -> Dict[str, Any]:
        return {
            "server": self.server,
            "name": self.name,
            "screen_id": self.screen_id,
            "code": self.code,
            "browser": self.explicit_browser,
            "cert_sha256": self.cert_sha256,
            "spki_sha256": self.spki_sha256,
            "insecure": self.insecure,
        }

    def request_stop(self) -> None:
        self._stop_requested = True

    def _persist_config_if_configured(self) -> None:
        if self._config_path is not None:
            try:
                save_config_file(self._config_path, self.to_config_dict())
            except OSError:
                pass

    def _http_json(
        self,
        method: str,
        path: str,
        payload: Optional[Dict[str, Any]] = None,
        timeout: float = HTTP_TIMEOUT_S,
    ) -> Dict[str, Any]:
        url = f"{self.server}{path}"
        headers = {"Accept": "application/json"}
        data: Optional[bytes] = None
        if payload is not None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json; charset=utf-8"

        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with self._opener.open(req, timeout=timeout) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
                return json.loads(raw) if raw.strip() else {}
        except urllib.error.HTTPError as exc:
            body_dict: Dict[str, Any] = {}
            try:
                raw = exc.read().decode("utf-8", errors="replace")
                parsed = json.loads(raw) if raw.strip() else {}
                if isinstance(parsed, dict):
                    body_dict = parsed
            except Exception:
                pass
            raise HttpError(exc.code, body_dict, str(exc)) from exc

    def _register(self) -> bool:
        _, browser_name = find_browser(self.explicit_browser)
        payload: Dict[str, Any] = {
            "name": self.name,
            "code": self.code,
            "platform": self.platform,
            "browser": browser_name,
        }
        if self.screen_id:
            payload["screen_id"] = self.screen_id

        data = self._http_json("POST", "/screen/agent/register", payload, timeout=HTTP_TIMEOUT_S)
        if not data.get("ok"):
            err = data.get("error", "unknown")
            msg = data.get("message", err)
            if err == "invalid_pair_code":
                raise HttpError(401, data, msg)
            raise RuntimeError(msg)

        new_sid = str(data.get("screen_id") or self.screen_id)
        sid_changed = bool(new_sid) and new_sid != self.screen_id
        self.screen_id = new_sid
        self.name = str(data.get("name") or self.name)
        self.agent_token = str(data.get("agent_token") or "")
        if sid_changed or self._code_unsaved:
            # The robot binds screen_id to this code: losing it would lock this PC out.
            self._persist_config_if_configured()
            self._code_unsaved = False

        browser_label = browser_name or "未检测到"
        _log(
            f"已上线待机: {self.name} (screen_id={self.screen_id}, "
            f"platform={self.platform}, browser={browser_label}) — 桌面保持干净，等待连接..."
        )
        return True

    def _report_status(self, status: str, error: str = "", browser: str = "") -> None:
        if not self.screen_id or not self.agent_token:
            return
        payload: Dict[str, Any] = {
            "screen_id": self.screen_id,
            "token": self.agent_token,
            "status": status,
        }
        if error:
            payload["error"] = error
        if browser:
            payload["browser"] = browser
        try:
            self._http_json("POST", "/screen/agent/status", payload, timeout=HTTP_TIMEOUT_S)
        except HttpError as exc:
            if exc.status == 401:
                self.agent_token = ""
        except Exception:
            pass

    def _unregister(self) -> None:
        if not self.screen_id or not self.agent_token:
            return
        payload = {"screen_id": self.screen_id, "token": self.agent_token}
        try:
            self._http_json("POST", "/screen/agent/unregister", payload, timeout=UNREGISTER_TIMEOUT_S)
        except Exception:
            pass

    def _poll_once(self) -> Optional[Dict[str, Any]]:
        query = urllib.parse.urlencode({
            "screen_id": self.screen_id,
            "token": self.agent_token,
            "timeout": str(POLL_TIMEOUT_S),
        })
        data = self._http_json("GET", f"/screen/agent/poll?{query}", timeout=POLL_HTTP_TIMEOUT_S)
        if not data.get("ok"):
            if data.get("error") == "unauthorized":
                raise HttpError(401, data, "unauthorized")
            raise RuntimeError(str(data.get("message") or data.get("error") or "poll failed"))
        cmd = data.get("command")
        return cmd if isinstance(cmd, dict) else None

    def _handle_command(self, cmd: Dict[str, Any]) -> None:
        action = str(cmd.get("cmd") or "").strip().lower()
        if action == "open":
            path = str(cmd.get("path") or "/screen")
            _log("收到投屏连接指令，正在启动独立全屏窗口...")
            ok, browser_name, err = self._browser.open(self.server, path)
            if ok:
                _log(f"全屏窗口已启动 ({browser_name})")
                self._report_status("opened", browser=browser_name)
            else:
                _log(f"无法打开全屏窗口: {err}")
                self._report_status("error", error=err, browser=browser_name)
        elif action == "close":
            _log("收到断开指令，正在关闭全屏窗口并恢复桌面...")
            self._browser.close()
            self._report_status("closed")
            _log("已恢复待机状态")

    def _check_manual_browser_close(self) -> None:
        if self._browser.check_exited():
            _log("检测到全屏窗口已被手动关闭，已清理临时目录并恢复待机")
            self._report_status("closed")

    def _sleep_interruptible(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while not self._stop_requested:
            remaining = end - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.25, remaining))

    def run(self) -> int:
        if self._pid_file is not None:
            _write_pid_file(self._pid_file)

        if self.server.lower().startswith("https://"):
            if self.cert_sha256:
                _log(f"TLS 模式: 已启用证书指纹固定 (SHA-256={self.cert_sha256[:16]}...)")
            elif self.insecure:
                _log("警告: 已启用 --insecure，将跳过 HTTPS 证书校验与浏览器证书检查（仅限可信局域网临时调试）！")
            else:
                _log("TLS 模式: 严格系统 CA 校验（若机器人使用自签名证书，请提供 --cert-sha256）")

        detected_path, detected_name = find_browser(self.explicit_browser)
        if detected_path:
            _log(f"已检测到浏览器: {detected_name} ({detected_path})")
        else:
            if self.explicit_browser:
                _log(f"警告: 指定的浏览器不存在 ({self.explicit_browser})")
            else:
                _log(f"警告: {NO_BROWSER_ERROR}，待机可注册但连接时将回报错误")

        _log(f"正在连接机器人 {self.server} ...")
        backoff = BACKOFF_MIN_S

        try:
            while not self._stop_requested:
                self._check_manual_browser_close()

                if not self.agent_token:
                    try:
                        self._register()
                        backoff = BACKOFF_MIN_S
                    except HttpError as exc:
                        if exc.status == 401:
                            msg = exc.body.get("message") or "配对码无效"
                            _log(f"注册被拒绝: {msg}，{backoff:.0f} 秒后重试...")
                        else:
                            _log(f"注册失败 (HTTP {exc.status})，{backoff:.0f} 秒后重试...")
                        self._sleep_interruptible(backoff)
                        backoff = min(backoff * 2.0, BACKOFF_MAX_S)
                        continue
                    except Exception as exc:
                        _log(f"无法连接机器人 ({exc})，{backoff:.0f} 秒后重试...")
                        self._sleep_interruptible(backoff)
                        backoff = min(backoff * 2.0, BACKOFF_MAX_S)
                        continue

                try:
                    cmd = self._poll_once()
                    backoff = BACKOFF_MIN_S
                    if cmd is not None:
                        self._handle_command(cmd)
                    else:
                        self._check_manual_browser_close()
                except HttpError as exc:
                    if exc.status == 401:
                        _log("会话已失效（可能机器人已重启），正在自动重新注册...")
                        self.agent_token = ""
                        backoff = BACKOFF_MIN_S
                        continue
                    _log(f"轮询失败 (HTTP {exc.status})，{backoff:.0f} 秒后重试...")
                    self._sleep_interruptible(backoff)
                    backoff = min(backoff * 2.0, BACKOFF_MAX_S)
                except KeyboardInterrupt:
                    break
                except Exception as exc:
                    if self._stop_requested:
                        break
                    _log(f"网络中断 ({exc})，{backoff:.0f} 秒后重连...")
                    self._sleep_interruptible(backoff)
                    backoff = min(backoff * 2.0, BACKOFF_MAX_S)
        except KeyboardInterrupt:
            pass
        finally:
            _log("正在退出，清理浏览器窗口并注销代理...")
            self._browser.close()
            self._unregister()
            if self._pid_file is not None:
                _clear_own_pid_file(self._pid_file)
            _log("已安全退出")
        return 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="screen_agent.py",
        description="Motus 远程屏幕零依赖 PC 待机代理（支持可选开机自启动与后台静默待机，按需弹出独立全屏窗口，断开自动恢复桌面）。",
    )
    parser.add_argument(
        "--server",
        default="",
        help="机器人服务地址，例如 http://192.168.1.50:15750（使用 --config 时可省略）",
    )
    parser.add_argument(
        "--name",
        default=None,
        help="显示在机器人上的屏幕名称（默认使用本机主机名）",
    )
    parser.add_argument(
        "--code",
        default=None,
        help="自定义配对码（至少 8 位字母或数字；默认随机生成并显示在窗口里）",
    )
    parser.add_argument(
        "--screen-id",
        default="",
        help="可选固定 screen_id（留空则由机器人自动分配并持久化）",
    )
    parser.add_argument(
        "--browser",
        default="",
        help="可选手动指定 Edge / Chrome / Chromium 可执行文件路径",
    )
    parser.add_argument(
        "--cert-sha256",
        default="",
        help="固定机器人自签名 HTTPS 证书的 SHA-256 指纹（64 位十六进制，不匹配则拒绝连接）",
    )
    parser.add_argument(
        "--spki-sha256",
        default="",
        help="可选机器人证书 SPKI SHA-256（Base64），传递给浏览器 --ignore-certificate-errors-spki-list 仅信任该密钥",
    )
    parser.add_argument(
        "--insecure",
        action="store_true",
        default=False,
        help="显式跳过 HTTPS 证书校验（默认关闭，仅限可信局域网临时调试）",
    )
    parser.add_argument(
        "--config",
        default="",
        help="指定本地 config.json 路径（开机自启动与持久化 screen_id 使用）",
    )
    parser.add_argument(
        "--autostart",
        action="store_true",
        default=False,
        help="不提示直接安装用户级开机自启动（无需管理员/sudo）",
    )
    parser.add_argument(
        "--no-autostart",
        action="store_true",
        default=False,
        help="跳过交互式开机自启动询问，仅当前窗口一次性运行",
    )
    parser.add_argument(
        "--background",
        action="store_true",
        default=False,
        help="非交互后台静默待机模式（由开机自启动调用）",
    )
    parser.add_argument(
        "--uninstall",
        action="store_true",
        default=False,
        help="卸载开机自启动项并清理本地配置目录后退出",
    )
    return parser.parse_args(argv)


def _is_interactive_tty() -> bool:
    try:
        return bool(sys.stdin and sys.stdin.isatty())
    except Exception:
        return False


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)

    if args.uninstall:
        res = uninstall_autostart()
        if res["removed"]:
            _log(f"已卸载开机自启动并清理本地文件: {', '.join(res['removed'])}")
        else:
            _log("未发现已安装的开机自启动项或本地配置目录，无需清理。")
        return 0

    install_dir = default_install_dir()
    explicit_cfg_path = pathlib.Path(args.config).expanduser() if args.config else None
    cfg: Dict[str, Any] = {}
    persist_cfg_path: Optional[pathlib.Path] = None

    if explicit_cfg_path is not None:
        if not explicit_cfg_path.is_file():
            _log(f"错误: 指定的配置文件不存在: {explicit_cfg_path}")
            return 2
        try:
            cfg = load_config_file(explicit_cfg_path)
        except Exception as exc:
            _log(f"错误: 读取配置文件失败 ({explicit_cfg_path}): {exc}")
            return 2
        persist_cfg_path = explicit_cfg_path
    elif not args.no_autostart:
        default_cfg = default_config_path(install_dir)
        if default_cfg.is_file():
            try:
                cfg = load_config_file(default_cfg)
                persist_cfg_path = default_cfg
            except Exception:
                cfg = {}

    cli_server = (args.server or "").strip().rstrip("/")
    cfg_server = str(cfg.get("server") or "").strip().rstrip("/")
    server = cli_server or cfg_server
    if not (server.startswith("http://") or server.startswith("https://")):
        _log("错误: --server 必须以 http:// 或 https:// 开头（或通过 --config 提供）")
        return 2

    same_server = (not cli_server) or (cli_server == cfg_server)
    hostname = socket.gethostname() or "PC"
    default_name = str(cfg.get("name") or "").strip() or hostname
    name = args.name.strip() if args.name is not None and args.name.strip() else default_name
    screen_id = (args.screen_id or "").strip() or str(cfg.get("screen_id") or "").strip()
    code = (
        args.code.strip()
        if args.code is not None
        else (str(cfg.get("code") or "").strip() if same_server else "")
    )
    browser_path = (args.browser or "").strip() or str(cfg.get("browser") or "").strip()
    cert_sha256 = (args.cert_sha256 or "").strip() or (
        str(cfg.get("cert_sha256") or "").strip() if same_server else ""
    )
    spki_sha256 = (args.spki_sha256 or "").strip() or (
        str(cfg.get("spki_sha256") or "").strip() if same_server else ""
    )
    insecure = bool(args.insecure) or (bool(cfg.get("insecure", False)) if same_server else False)

    interactive_setup = (
        (not args.background)
        and (not args.autostart)
        and (not args.no_autostart)
        and _is_interactive_tty()
    )

    want_autostart = bool(args.autostart)
    if interactive_setup:
        if args.name is None:
            try:
                entered_name = input(f"请输入此电脑屏幕名称 [默认: {name}]: ").strip()
                if entered_name:
                    name = entered_name
            except (EOFError, KeyboardInterrupt):
                print("", flush=True)
                return 0
        try:
            ans = input("是否设为开机自启动（后台静默待机，以后开机自动连接机器人）？[Y/n]: ").strip().lower()
            want_autostart = ans in ("", "y", "yes")
        except (EOFError, KeyboardInterrupt):
            print("", flush=True)
            return 0

    try:
        agent = ScreenAgent(
            server=server,
            name=name,
            code=code,
            screen_id=screen_id,
            browser_path=browser_path,
            cert_sha256=cert_sha256,
            spki_sha256=spki_sha256,
            insecure=insecure,
            config_path=persist_cfg_path,
            pid_file=(install_dir / "agent.pid") if (args.background or persist_cfg_path is not None) else None,
        )
    except ValueError as exc:
        _log(f"参数错误: {exc}")
        return 2

    if not args.background:
        _log(f"本机配对码: {agent.code}（填到机器人 remote_screen 卡片设置的「配对码」，再点击配对按钮）")

    if want_autostart:
        # Attempt one quick registration first so robot-assigned screen_id is saved into config.json.
        try:
            agent._register()
        except Exception as exc:
            _log(f"提示: 首次连接尚未就绪 ({exc})，后台代理启动后会自动持续重连。")

        try:
            info = install_autostart(agent.to_config_dict(), install_dir=install_dir)
            agent._config_path = pathlib.Path(info["config_path"])
            _log(f"已开启开机自启动: {info['autostart_artifact']}")
            _log(f"配置已保存至: {info['config_path']}")
            _log(f"如需取消开机自启动并卸载，请运行: python3 \"{info['installed_script']}\" --uninstall")
        except Exception as exc:
            _log(f"警告: 安装开机自启动失败 ({exc})，将继续在当前窗口待机。")
            want_autostart = False

        if want_autostart and interactive_setup:
            # Hand off seamlessly to detached silent background process so closing this window keeps the screen online.
            try:
                if not info.get("launchctl_loaded"):
                    spawn_background_agent(
                        pathlib.Path(info["installed_script"]),
                        pathlib.Path(info["config_path"]),
                    )
                _log(f"已在后台静默启动待机代理。记下配对码 {agent.code} 后即可关闭此窗口。")
                return 0
            except Exception as exc:
                _log(f"警告: 后台拉起失败 ({exc})，将在当前窗口继续保持待机（请最小化不要关闭）。")

    if not args.background and not want_autostart:
        _log("当前以一次性待机模式运行，请最小化此窗口保持在线（关闭窗口将停止待机）。")

    def _handle_signal(signum: int, _frame: Any) -> None:
        agent.request_stop()
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, _handle_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_signal)

    return agent.run()


if __name__ == "__main__":
    sys.exit(main())
