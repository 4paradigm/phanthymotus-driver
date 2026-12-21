"""Drive the visitor-management website in a dedicated Edge profile.

This is the only file that knows the visitor site.  It reads visits through the
site's own query API (replaying the logged-in page's auth headers) and prints a
badge by clicking the site's "打印访客贴" action, with Edge in kiosk-printing
mode so the job goes straight to the Windows default printer.

Runs on the front-desk PC, inside the interactive user's session (see worker.py).
Only the standard library is imported at module level; Playwright is imported
when a browser is actually needed.
"""

from __future__ import annotations

import base64
import json
import re
import shutil
import sqlite3
import subprocess
import sys
import tempfile
import time
from contextlib import closing, contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit
from urllib.request import urlopen


QUERY_PATH = "/smart-admin-api/visitInfo/page/query"
NOT_ADMITTED, ADMITTED, LEFT = "未入场", "已入场", "已离场"
STATUSES = (NOT_ADMITTED, ADMITTED, LEFT)
_QUERY_PAGE_SIZE = 100
_QUERY_MAX_PAGES = 50


class _Timings:
    """Where a job's time went, for worker.log: `launch=2.1 load=0.8 ...`.

    A slow `login_required` was reported from the front desk with nothing to
    say which step was slow; every step that can take seconds records itself.
    """

    def __init__(self):
        self._marks: list[tuple[str, float]] = []

    def reset(self) -> None:
        self._marks = []

    @contextmanager
    def phase(self, name: str):
        started = time.monotonic()
        try:
            yield
        finally:
            self._marks.append((name, time.monotonic() - started))

    def report(self) -> str:
        return " ".join(f"{name}={seconds:.1f}" for name, seconds in self._marks)


timings = _Timings()


class SiteError(RuntimeError):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


@dataclass(frozen=True)
class Visit:
    visit_id: str
    name: str
    phone_tail: str = ""
    host: str = ""
    visit_time: str = ""
    reason: str = ""
    status: str = ""
    booking_code: str = ""

    def public(self) -> dict:
        return {"name": self.name, "host": self.host, "time": self.visit_time,
                "reason": self.reason, "tail": self.phone_tail, "status": self.status}


# ── Parsing the query response ───────────────────────────────────────────────

_ALIASES = {
    "id": ("visitId", "visitorId", "visitorInfoId", "id", "code", "number"),
    "name": ("visitorName", "visitName", "name"),
    "phone": ("visitorPhone", "phone", "mobile", "contactWay", "contact"),
    "host": ("bookingPerson", "hostName", "receiverName", "interviewedName", "reserveName",
             "inviteName", "employeeName"),
    "time": ("visitStartDate", "visitTime", "arriveTime", "appointmentTime", "reserveTime", "startTime"),
    "reason": ("visitReasonName", "reasonName", "visitReason", "reason"),
    "status": ("visitorStatusName", "statusName", "visitStatusName", "visitorStatus", "status"),
}
_STATUS_CODES = {"0": NOT_ADMITTED, "1": ADMITTED, "2": LEFT}


def _pick(node: dict, keys: tuple[str, ...]) -> str:
    for key in keys:
        value = node.get(key)
        if value not in (None, "") and not isinstance(value, (dict, list)):
            return str(value).strip()
    return ""


def _status(value: str) -> str:
    return _STATUS_CODES.get(value, value)


def extract_visits(payload: Any) -> list[Visit]:
    """Every visitor row in a query response.

    A booking (which carries the host, time and booking code) holds its guests
    in `visitGuestVOList`; guest fields override what they inherit.  Only the
    last four digits of a phone number are kept.
    """
    found: dict[tuple[str, str, str], Visit] = {}

    def walk(node: Any, inherited: dict[str, str]) -> None:
        if isinstance(node, list):
            for item in node:
                walk(item, inherited)
            return
        if not isinstance(node, dict):
            return
        context = dict(inherited)
        if isinstance(node.get("visitGuestVOList"), list):
            context["booking_code"] = _pick(node, ("code",))
        for field in ("host", "time", "reason", "status", "id"):
            value = _pick(node, _ALIASES[field])
            if value:
                context[field] = _status(value) if field == "status" else value
        name = _pick(node, _ALIASES["name"])
        if name and context.get("id"):
            visit = Visit(
                visit_id=context["id"], name=name,
                phone_tail=_pick(node, _ALIASES["phone"])[-4:],
                host=context.get("host", ""), visit_time=context.get("time", ""),
                reason=context.get("reason", ""), status=context.get("status", ""),
                booking_code=context.get("booking_code", ""),
            )
            found[(visit.visit_id, visit.name, visit.phone_tail)] = visit
        for child in node.values():
            if isinstance(child, (dict, list)):
                walk(child, context)

    walk(payload, {})
    return list(found.values())


def _int_field(node: dict, keys: tuple[str, ...]) -> int | None:
    for key in keys:
        value = node.get(key)
        if isinstance(value, bool):
            continue
        if isinstance(value, int):
            return value
        if isinstance(value, str) and value.strip().isdigit():
            return int(value.strip())
    return None


def _page_info(payload: Any) -> tuple[int | None, int | None, int | None, int | None]:
    """Return (pages, total, row_count, page_size) from a query response."""
    if not isinstance(payload, dict):
        return None, None, len(payload) if isinstance(payload, list) else None, None
    container = payload.get("data") if isinstance(payload.get("data"), dict) else payload
    pages = _int_field(container, ("pages", "totalPages", "totalPage"))
    total = _int_field(container, ("total", "totalCount", "count"))
    page_size = _int_field(container, ("pageSize", "size", "limit"))
    rows = next((container[k] for k in ("list", "records", "rows", "items")
                 if isinstance(container.get(k), list)), None)
    return pages, total, (len(rows) if rows is not None else None), page_size


def auth_headers(headers: dict[str, str]) -> dict[str, str]:
    """The application's own auth headers, never cookies or transport headers."""
    return {str(k).lower(): str(v) for k, v in headers.items()
            if str(k).lower() != "cookie"
            and any(m in str(k).lower() for m in ("authorization", "token", "csrf", "xsrf", "tenant"))}


# ── Keeping the operator's login across the Edge windows we open and close ───
#
# The visitor site hands out a JWT (cookie `token`, header `x-access-token`)
# that it treats as a browser session. A persistent Edge profile still throws a
# session-scoped cookie away when its last process exits — and the automation
# Edge this worker launches (when no login window is open) goes down with the
# worker's scheduled task after every job. The operator
# then finds the login gone and has to sign in again, while a normal Edge that
# is never closed stays signed in for hours.
#
# So the login is copied out of the plain login window over CDP before that
# window is closed, saved next to the profile, and replayed into every
# automation Edge. Session cookies get the JWT's own expiry so they survive the
# restart; if the site's session really ends, the next page load still comes
# back as login_required and the operator signs in again.

_STATE_NAME = "auth_state.json"
_LOCAL_STORAGE_JS = """
(data => {
  const values = data[location.origin];
  if (!values) return;
  for (const key in values) {
    try { localStorage.setItem(key, values[key]); } catch (e) {}
  }
})(%s);
"""


def _state_file(profile_dir: Path) -> Path:
    """Where the login snapshot lives, inside the profile it belongs to.

    Edge ignores files it did not create in its user-data-dir, and keeping it
    here ties the snapshot to the same lifecycle as the profile.
    """
    return profile_dir / _STATE_NAME


def _jwt_exp(value: str) -> int:
    """The `exp` claim of a JWT, or 0 when the value is not one."""
    try:
        body = value.split(".")[1]
        body += "=" * (-len(body) % 4)
        claims = json.loads(base64.urlsafe_b64decode(body.encode("ascii")))
        return int(claims.get("exp") or 0)
    except (IndexError, AttributeError, ValueError, TypeError):
        return 0


def _logged_in(state: dict, now: float | None = None) -> bool:
    """Does a storage state carry a token that has not expired?"""
    now = time.time() if now is None else now
    for cookie in state.get("cookies") or []:
        value = str(cookie.get("value") or "")
        exp = _jwt_exp(value)
        if exp:
            if exp > now:
                return True
            continue   # an expired JWT is a logout, not a login
        if value and str(cookie.get("name") or "").lower() in ("token", "x-access-token",
                                                                "access_token", "authorization"):
            return True
    for origin in state.get("origins") or []:
        if any(_jwt_exp(str(value or "")) > now
               for value in (origin.get("localStorage") or {}).values()):
            return True
    return False


def _persist_login_cookies(state: dict, now: float | None = None) -> dict:
    """Give session cookies an expiry so closing Edge no longer ends the login.

    Use the JWT's own `exp` where we can read it, otherwise a day. The server
    still rejects an expired token, so this only keeps a live login alive; it
    cannot make a dead one work.
    """
    now = time.time() if now is None else now
    fallback = int(now) + 24 * 60 * 60
    for cookie in state.get("cookies") or []:
        if not cookie.get("expires") or cookie["expires"] <= 0:
            cookie["expires"] = _jwt_exp(str(cookie.get("value") or "")) or fallback
    return state


def _write_login_state(profile_dir: Path, state: dict) -> bool:
    """Save a logged-in snapshot; refuse to overwrite it with a logged-out one."""
    if not _logged_in(state):
        return False
    _persist_login_cookies(state)
    target = _state_file(profile_dir)
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".tmp")
        temporary.write_text(json.dumps(state, ensure_ascii=False), encoding="utf-8")
        temporary.replace(target)
        return True
    except OSError:
        return False


def capture_login_state(profile_dir: Path) -> bool:
    """Copy the operator's login out of the plain Edge before it is closed.

    `open_for_login` starts that window with --remote-debugging-port=0, so we
    can attach over CDP. This has to run *before* close_profile_edge: the whole
    problem is that closing the window is what loses the login.
    """
    try:
        port = int((profile_dir / "DevToolsActivePort").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return False
    try:
        from playwright.sync_api import sync_playwright
        pw = sync_playwright().start()
    except Exception:
        return False
    try:
        browser = pw.chromium.connect_over_cdp(f"http://127.0.0.1:{port}")
        try:
            contexts = browser.contexts
            return bool(contexts) and _write_login_state(profile_dir, contexts[0].storage_state())
        finally:
            browser.close()   # disconnect only; the operator's window stays open
    except Exception:
        return False
    finally:
        try:
            pw.stop()
        except Exception:
            pass


# Installed into every page: the site's print page calls window.print() as soon
# as it loads, before its images and fonts are in, and closes itself right after.
# Delay the print until the badge has rendered, record progress in
# window.__badgePrint, and hold the close until afterprint.
_PRINT_READY_JS = """
(() => {
  if (window.__badgePrintInstalled) return;
  window.__badgePrintInstalled = true;
  const nativePrint = window.print.bind(window), nativeClose = window.close.bind(window);
  let closeWanted = false;
  window.__badgePrint = 'idle';
  window.addEventListener('afterprint', () => {
    window.__badgePrint = 'complete';
    if (closeWanted) setTimeout(nativeClose, 2000);
  });
  window.close = () => {
    if (window.__badgePrint === 'preparing' || window.__badgePrint === 'submitted') { closeWanted = true; return; }
    nativeClose();
  };
  window.print = () => {
    if (window.__badgePrint === 'preparing') return;
    window.__badgePrint = 'preparing';
    const images = Array.from(document.images || []).map(img => img.complete ? null :
      new Promise(done => { img.addEventListener('load', done, {once: true});
                            img.addEventListener('error', done, {once: true}); }));
    const fonts = document.fonts && document.fonts.ready ? document.fonts.ready.catch(() => {}) : null;
    Promise.race([Promise.all([...images, fonts]), new Promise(done => setTimeout(done, 5000))])
      .then(() => new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done))))
      .then(() => new Promise(done => setTimeout(done, 1500)))
      .then(() => { window.__badgePrint = 'submitted'; nativePrint(); });
  };
})();
"""


def _powershell(script: str, timeout: float = 10) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-Command",
         "$ErrorActionPreference='Stop'; [Console]::OutputEncoding=[Text.Encoding]::UTF8; " + script],
        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout,
        check=False, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))


def use_printer(name: str) -> None:
    """Make `name` the Windows default printer, which is where kiosk printing goes.

    Only because install.ps1 sets Edge's PrintPreviewUseSystemDefaultPrinter
    policy; without it Edge prints to the printer it last used.
    """
    if not name:
        return
    quoted = name.replace("'", "''")
    default = "(Get-CimInstance Win32_Printer | Where-Object Default | Select-Object -First 1).Name"
    check = _powershell(
        f"$ps = @(Get-CimInstance Win32_Printer); "
        f"if (-not ($ps | Where-Object Name -eq '{quoted}')) {{ exit 3 }}; "
        f"($ps | Where-Object Default | Select-Object -First 1).Name")
    if check.returncode == 3:
        raise SiteError("printer_not_installed", f"前台电脑没有安装打印机“{name}”")
    if check.returncode:
        raise SiteError("printer_check_failed", "无法读取 Windows 打印机：" + (check.stderr or check.stdout).strip()[:200])
    if check.stdout.strip() == name:
        return
    # PrintUI, not WScript.Network: the latter can hang without a desktop.
    subprocess.run(["rundll32.exe", "printui.dll,PrintUIEntry", "/y", "/n", name], timeout=10, check=False)
    time.sleep(0.75)
    if _powershell(default).stdout.strip() != name:
        raise SiteError("printer_switch_failed", f"无法把默认打印机切换为“{name}”")


# Win32_Printer.DetectedErrorState values that mean it cannot print now. 0/1
# ("unknown"/"other") are routine on healthy drivers, so they are not failures.
_PRINTER_ERROR_STATE = {
    4: "缺纸", 6: "没碳粉", 7: "门没关", 8: "卡纸", 9: "离线", 10: "需要维护", 11: "出纸口满",
}
# Win32_Printer.PrinterStatus (not the deprecated PrinterState, whose numbering
# differs: there 9 is "I/O Active" and 11 is "Printing", so the check right after
# the click would call a busy printer broken). 2 is Unknown, routine on healthy
# drivers; 3-6 are idle/printing/warming up/stopped, so only clear problems fail.
_PRINTER_STATE = {7: "离线", 8: "已暂停", 9: "报错", 11: "不可用"}
# Win32_PrintJob.StatusMask bits that mean a queued job is stuck. JobStatus is
# the free-form text form of the same thing ("Error | Printing"), not a number.
_JOB_STATUS_BITS = {2: "出错", 32: "离线", 64: "缺纸", 512: "被阻塞", 1024: "需要人工"}


def printer_problem(name: str = "") -> str:
    """Why the target printer cannot print now, or "" when it looks usable.

    `name` empty means the Windows default printer (what kiosk printing uses).
    Only explicit error states are failures: healthy drivers often report
    DetectedErrorState 0/1 ("unknown"), and treating that as an error would
    block every normal print.
    """
    quoted = name.replace("'", "''")
    select = (f"Get-CimInstance Win32_Printer | Where-Object Name -eq '{quoted}' | Select-Object -First 1"
              if quoted else "Get-CimInstance Win32_Printer | Where-Object Default | Select-Object -First 1")
    check = _powershell(
        f"$p = {select}; "
        "if (-not $p) { 'missing' } else { "
        "\"$($p.WorkOffline)|$($p.DetectedErrorState)|$($p.PrinterStatus)\" }")
    if check.returncode:
        raise SiteError("printer_check_failed",
                        "无法读取 Windows 打印机：" + (check.stderr or check.stdout).strip()[:200])
    parts = check.stdout.strip().split("|")
    if parts[0] == "missing":
        return f"“{name}”没有安装" if name else "没有默认打印机"
    try:
        offline = parts[0].strip().lower() in ("true", "1")
        error_state = int(parts[1])
        state = int(parts[2])
    except (IndexError, ValueError):
        return ""   # unreadable output: do not invent a failure
    if offline:
        return "离线"
    if error_state in _PRINTER_ERROR_STATE:
        return _PRINTER_ERROR_STATE[error_state]
    if state in _PRINTER_STATE:
        return _PRINTER_STATE[state]
    return ""


def _queue_name(name: str) -> str:
    """The printer name to match in the spooler, quoted for PowerShell."""
    if name:
        return name.replace("'", "''")
    # Resolve the default printer here so another queue is not blamed.
    return _powershell(
        "(Get-CimInstance Win32_Printer | Where-Object Default | Select-Object -First 1).Name"
    ).stdout.strip().replace("'", "''")


def queued_job_ids(name: str = "") -> set[int]:
    """Job ids already queued for `name`, captured before a print is clicked.

    Win32_PrintJob.Name is "<printer>, <job id>", so the printer is matched as a
    literal prefix rather than with -like, where [ ] and * are wildcards.
    """
    quoted = _queue_name(name)
    if not quoted:
        return set()
    jobs = _powershell(
        "Get-CimInstance Win32_PrintJob -ErrorAction SilentlyContinue | "
        f"Where-Object {{ $_.Name.StartsWith('{quoted}, ', [StringComparison]::OrdinalIgnoreCase) }} | ForEach-Object {{ $_.JobId }}")
    if jobs.returncode:
        return set()
    ids = set()
    for line in jobs.stdout.splitlines():
        try:
            ids.add(int(line.strip()))
        except ValueError:
            continue
    return ids


def queued_job_problem(name: str = "", ignore: set[int] | frozenset = frozenset()) -> str:
    """A stuck job this print created, or "" when none is.

    `ignore` holds the job ids that were already queued before the click: an
    old paused/error job must not be blamed on this badge and cause a retry.
    """
    quoted = _queue_name(name)
    if not quoted:
        return ""
    jobs = _powershell(
        "Get-CimInstance Win32_PrintJob -ErrorAction SilentlyContinue | "
        f"Where-Object {{ $_.Name.StartsWith('{quoted}, ', [StringComparison]::OrdinalIgnoreCase) }} | "
        "ForEach-Object { \"$($_.JobId)|$($_.StatusMask)\" }")
    if jobs.returncode:
        return ""   # the spooler check is advisory; a failed query is not a failure
    for line in jobs.stdout.splitlines():
        job_id, _, status_text = line.strip().partition("|")
        try:
            job_id, status = int(job_id), int(status_text)
        except ValueError:
            continue
        if job_id in ignore:
            continue
        for bit, reason in sorted(_JOB_STATUS_BITS.items()):
            if status & bit:
                return reason
    return ""


def close_profile_edge(profile_dir: Path) -> None:
    """Close any Edge window using this profile (e.g. the one left open for login).

    Playwright cannot open a profile another Edge process holds.
    """
    path = str(profile_dir).replace("'", "''")
    with timings.phase("close_edge"):
        _close_profile_edge(path)


def _close_profile_edge(path: str) -> None:
    # Give Edge time to close normally and flush its cookie/localStorage writes
    # before the forced kill. A login made seconds earlier was being lost to the
    # old 3 s deadline: the process died with the cookie still only in memory.
    _powershell(
        f"$p = @(Get-CimInstance Win32_Process -Filter \"Name='msedge.exe'\" | "
        f"Where-Object {{ $_.CommandLine -and $_.CommandLine.IndexOf('{path}', [StringComparison]::OrdinalIgnoreCase) -ge 0 }}); "
        "$ids = @($p | ForEach-Object { $_.ProcessId }); "
        "$ids | ForEach-Object { (Get-Process -Id $_ -ErrorAction SilentlyContinue).CloseMainWindow() } | Out-Null; "
        "if ($ids.Count) { "
        "for ($i = 0; $i -lt 40; $i++) { "
        "if (-not (Get-Process -Id $ids -ErrorAction SilentlyContinue)) { break }; "
        "Start-Sleep -Milliseconds 200 }; "
        "$ids | ForEach-Object { Stop-Process -Id $_ -Force -ErrorAction SilentlyContinue } }",
        timeout=30)


def login_window_open(profile_dir: Path) -> bool:
    """Is a login window (ours, not Playwright's) open on this profile?

    Counts browser main processes only (no --type=), and not Playwright's own,
    which it launches with --remote-debugging-pipe.
    """
    path = str(profile_dir).replace("'", "''")
    with timings.phase("scan_edge"):
        found = _powershell(
            f"@(Get-CimInstance Win32_Process -Filter \"Name='msedge.exe'\" | Where-Object {{ $_.CommandLine -and "
            f"$_.CommandLine.IndexOf('{path}', [StringComparison]::OrdinalIgnoreCase) -ge 0 -and "
            "$_.CommandLine -notmatch '--type=|--remote-debugging-pipe' }).Count")
    return found.stdout.strip() not in ("", "0")


def open_for_login(profile_dir: Path, url: str) -> None:
    """Open the dedicated Edge window from its own scheduled task.

    The task keeps Edge alive after the worker exits, so the operator's page
    (and the username/password typed into it) survives between jobs instead of
    being thrown away and re-entered. A front desk that has not been upgraded
    yet falls back to starting Edge directly from here.
    """
    if login_window_open(profile_dir):
        return
    request = profile_dir.parent / "login_window.json"
    request.parent.mkdir(parents=True, exist_ok=True)
    request.write_text(json.dumps({"profile": str(profile_dir), "url": url or "about:blank"},
                                  ensure_ascii=False), encoding="utf-8")
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    started = subprocess.run(["schtasks.exe", "/run", "/tn", "Visitor Login Window"],
                             capture_output=True, check=False, creationflags=flags)
    if started.returncode == 0:
        return
    # Not upgraded yet, or the task is unavailable: start it in this process.
    # A DevTools port, so the tabs open in it can be listed (open_pages). Port 0
    # lets Edge pick a free one and write it to DevToolsActivePort; it listens
    # on 127.0.0.1 only.
    subprocess.Popen(["cmd.exe", "/c", "start", "", "msedge", f"--user-data-dir={profile_dir}",
                      "--no-first-run", "--disable-session-crashed-bubble", "--kiosk-printing",
                      "--remote-debugging-port=0", url or "about:blank"], creationflags=flags)


def _devtools_port(profile_dir: Path) -> int:
    """The DevTools port Edge wrote for this profile, or 0 when it is not open."""
    try:
        return int((profile_dir / "DevToolsActivePort").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return 0


def _offerable(url: str) -> bool:
    return urlsplit(url).scheme in ("http", "https") and "login" not in url.lower()


def open_pages(profile_dir: Path) -> list[dict]:
    """Tabs open right now in the login window, read from its DevTools port.

    Empty when that window is not open, or was opened without the port.
    """
    try:
        port = int((profile_dir / "DevToolsActivePort").read_text().split()[0])
        with urlopen(f"http://127.0.0.1:{port}/json/list", timeout=3) as resp:
            targets = json.load(resp)
    except (OSError, ValueError, IndexError):
        return []
    pages, seen = [], set()
    for t in targets:
        url = t.get("url", "")
        # One entry per page, however many tabs show it. Each time a list or
        # print takes the profile over, Edge is closed; reopened, it restores
        # the old tabs and opens the page again, so the same URL piles up and
        # every 检测 offered it once more.
        if t.get("type") == "page" and _offerable(url) and url not in seen:
            seen.add(url)
            pages.append({"url": url, "title": t.get("title") or ""})
    return pages


def recent_pages(profile_dir: Path, limit: int = 10) -> list[dict]:
    """Pages to offer for 访客列表网页: the tabs open in the dedicated Edge now,
    then the ones its history remembers.

    The open tabs come first because history cannot be relied on: a list or
    print closes the login window to take the profile over, Edge is killed if it
    does not close in time, and visits it had not yet written are lost — on the
    front desk the history held the first page opened and nothing after.
    """
    pages = open_pages(profile_dir)
    history = profile_dir / "Default" / "History"
    rows = []
    if history.is_file():
        with tempfile.TemporaryDirectory() as tmp:
            copy = Path(tmp) / "History"
            shutil.copyfile(history, copy)
            with closing(sqlite3.connect(copy)) as db:
                rows = db.execute("SELECT url, title FROM urls ORDER BY last_visit_time DESC LIMIT 200").fetchall()
    for url, title in rows:
        if _offerable(url) and url not in (p["url"] for p in pages):
            pages.append({"url": url, "title": title or ""})
    return pages[:limit]


class VisitorSite:
    def __init__(self, list_url: str, profile_dir: Path):
        parts = urlsplit(list_url)
        if parts.scheme not in ("http", "https") or not parts.netloc:
            raise SiteError("page_url_required", "请在卡片配置中填写访客列表网页地址")
        self.list_url = list_url
        self.query_url = f"{parts.scheme}://{parts.netloc}{QUERY_PATH}"
        self.profile_dir = profile_dir
        self._pw = self._context = self._page = None
        self._cdp = None           # CDP connection to the operator's window, if attached
        self._attached = False
        self._headless = True
        self._headers: dict[str, str] | None = None

    # ── Browser ──────────────────────────────────────────────────────────────

    def _browser(self, headless: bool = True):
        """The automation Edge: reuse the operator's window, else start one.

        While the operator's dedicated window is open, drive it over CDP instead
        of closing it: the page (and the username/password typed into it) must
        survive, so an expired session only asks for the verification code.
        Otherwise a headless context reads, and printing opens a real window —
        kiosk printing does nothing headless.
        """
        switched_own_context = False
        if self._context is not None and not self._attached and self._headless != headless:
            self._close_context()
            switched_own_context = True
        if self._page is not None and not self._page.is_closed():
            return self._page
        if self._context is None:
            from playwright.sync_api import sync_playwright
            if self._pw is None:
                with timings.phase("playwright"):
                    self._pw = sync_playwright().start()
            port = _devtools_port(self.profile_dir)
            if port and login_window_open(self.profile_dir):
                # Reuse the operator's window instead of closing it and starting
                # a new one. That page, and the username/password already typed
                # into it, is what has to survive until the next sign-in.
                with timings.phase("attach_login"):
                    self._cdp = self._pw.chromium.connect_over_cdp(f"http://127.0.0.1:{port}")
                contexts = self._cdp.contexts
                if contexts:
                    self._context, self._headless, self._attached = contexts[0], False, True
                    # The window was started outside Playwright, so install the
                    # print-page hook here too. Without it __badgePrint never
                    # appears and every print waits out the full submit timeout.
                    self._context.add_init_script(script=_PRINT_READY_JS)
                else:
                    self._cdp.close()
                    self._cdp = None
            if self._context is None:
                if not switched_own_context:
                    close_profile_edge(self.profile_dir)
                try:
                    with timings.phase("launch_headless" if headless else "launch_window"):
                        self._context = self._pw.chromium.launch_persistent_context(
                            str(self.profile_dir), channel="msedge", headless=headless, accept_downloads=False,
                            args=["--no-first-run", "--disable-session-crashed-bubble", "--kiosk-printing"])
                except Exception as exc:
                    if not switched_own_context:
                        raise SiteError("edge_start_failed", f"无法启动专用 Edge：{exc}") from exc
                    close_profile_edge(self.profile_dir)
                    try:
                        with timings.phase("launch_headless" if headless else "launch_window"):
                            self._context = self._pw.chromium.launch_persistent_context(
                                str(self.profile_dir), channel="msedge", headless=headless, accept_downloads=False,
                                args=["--no-first-run", "--disable-session-crashed-bubble", "--kiosk-printing"])
                    except Exception as retry_exc:
                        raise SiteError("edge_start_failed", f"无法启动专用 Edge：{retry_exc}") from retry_exc
                self._headless = headless
                self._context.add_init_script(script=_PRINT_READY_JS)
                self._restore_login_state()
        self._page = next((p for p in self._context.pages if not p.is_closed()), None) or self._context.new_page()
        return self._page

    def _restore_login_state(self) -> None:
        """Put the saved login back into a freshly launched automation Edge."""
        try:
            state = json.loads(_state_file(self.profile_dir).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        if not _logged_in(state):
            # An expired snapshot is not a login; do not retain the plaintext JWT.
            try:
                _state_file(self.profile_dir).unlink()
            except OSError:
                pass
            return
        cookies = state.get("cookies") or []
        if cookies:
            try:
                self._context.add_cookies(cookies)
            except Exception:
                pass
        origins = {o.get("origin"): o.get("localStorage") or {} for o in state.get("origins") or []}
        if any(origins.values()):
            self._context.add_init_script(script=_LOCAL_STORAGE_JS % json.dumps(origins, ensure_ascii=False))

    def _remember(self) -> None:
        """Refresh the snapshot after a load proves the login still works."""
        try:
            if self._context is not None:
                _write_login_state(self.profile_dir, self._context.storage_state())
        except Exception:
            pass

    def _close_context(self) -> None:
        try:
            if self._attached and self._cdp is not None:
                self._cdp.close()   # disconnect; leave the operator's Edge open
            elif self._context is not None:
                self._context.close()
        except Exception:
            pass
        self._context = self._page = self._cdp = None
        self._attached = False
        self._headers = None

    def close(self) -> None:
        self._close_context()
        try:
            if self._pw is not None:
                self._pw.stop()
        except Exception:
            pass
        self._pw = None

    @staticmethod
    def _check_login(page) -> None:
        if "login" in page.url.lower():
            raise SiteError("login_required", "访客系统需要登录")

    def _load_list(self, page) -> dict[str, str]:
        """Open the list page and capture the headers of its own visit query."""
        from playwright.sync_api import TimeoutError as Timeout

        # Never navigate away from the operator's login page: the typed
        # username/password has to survive until they finish signing in.
        self._check_login(page)
        captured = []
        observe = lambda r: captured.append(r) if QUERY_PATH in r.url and r.method == "POST" else None
        page.on("request", observe)
        try:
            try:
                with timings.phase("load"):
                    if page.url == self.list_url:
                        response = page.reload(wait_until="domcontentloaded", timeout=10000)
                    else:
                        response = page.goto(self.list_url, wait_until="domcontentloaded", timeout=10000)
            except Timeout as exc:
                self._check_login(page)
                raise SiteError("page_load_timeout", "访客网页加载超时，请检查前台电脑网络") from exc
            self._check_login(page)
            if response is not None and response.status >= 400:
                raise SiteError("page_http_error", f"访客网页返回 HTTP {response.status}")
            with timings.phase("settle"):
                self._settle(page, captured)
            if not captured:
                # The list may wait for a click on its search button.
                button = page.get_by_role("button", name=re.compile("查询|搜索")).first
                try:
                    with page.expect_request(lambda r: QUERY_PATH in r.url and r.method == "POST",
                                             timeout=5000) as request:
                        button.click(timeout=3000)
                    captured.append(request.value)
                except Timeout as exc:
                    self._check_login(page)
                    raise SiteError("query_not_found", "访客网页上没有找到访客查询，请确认填写的是访客列表页地址") from exc
            headers = auth_headers(captured[-1].all_headers())
            self._remember()
            return headers
        finally:
            page.remove_listener("request", observe)

    def _settle(self, page, captured: list, seconds: float = 2.0) -> None:
        """Wait briefly for the list's own query, or for the site to send us to login.

        The site is a single-page app: DOMContentLoaded fires on the list URL and
        its router moves to the login page only once its script has run. Checking
        the URL once there missed that, and the logged-out case then sat through
        the search-button wait below (3–5 s) before noticing.
        """
        deadline = time.monotonic() + seconds
        while not captured and time.monotonic() < deadline:
            self._check_login(page)
            page.wait_for_timeout(100)
        self._check_login(page)

    def _fetch_page(self, page, headers: dict[str, str], day: str, page_num: int) -> Any:
        body = {"bookingPerson": "", "contacts": "", "orders": [{"asc": False, "column": "visit_start_date"}],
                "pageNum": page_num, "pageSize": _QUERY_PAGE_SIZE, "reasonId": None, "status": None,
                "visitTimeBegin": f"{day} 00:00:00", "visitTimeEnd": f"{day} 23:59:59"}
        result = page.evaluate("""async ([url, body, headers]) => {
            const r = await fetch(url, {method: 'POST', credentials: 'include',
              headers: {'Accept': 'application/json', 'Content-Type': 'application/json', ...headers},
              body: JSON.stringify(body)});
            return {status: r.status, url: r.url, text: await r.text()};
        }""", [self.query_url, body, headers])
        if result["status"] in (401, 403) or "login" in result["url"].lower():
            raise SiteError("login_required", "访客系统登录已失效，请在前台电脑的 Edge 里重新登录")
        if result["status"] >= 400:
            raise SiteError("query_http_error", f"访客查询返回 HTTP {result['status']}")
        try:
            payload = json.loads(result["text"].lstrip("\ufeff"))
        except ValueError as exc:
            raise SiteError("query_not_json", "访客查询没有返回有效数据") from exc
        if isinstance(payload, dict) and (str(payload.get("code")).lower() in ("401", "403", "unauthorized")
                                          or "登录" in str(payload.get("msg") or payload.get("message") or "")):
            raise SiteError("login_required", "访客系统登录已失效，请在前台电脑的 Edge 里重新登录")
        return payload

    def _query_pages(self, page, headers: dict[str, str], day: str) -> list[Visit]:
        combined: dict[tuple[str, str, str], Visit] = {}
        seen_rows = 0
        with timings.phase("query"):
            for page_num in range(1, _QUERY_MAX_PAGES + 1):
                payload = self._fetch_page(page, headers, day, page_num)
                page_visits = extract_visits(payload)
                before = len(combined)
                for visit in page_visits:
                    combined[(visit.visit_id, visit.name, visit.phone_tail)] = visit
                pages, total, row_count, page_size = _page_info(payload)
                if row_count is not None:
                    seen_rows += row_count
                if pages is not None and pages > _QUERY_MAX_PAGES:
                    raise SiteError(
                        "query_incomplete",
                        f"访客查询共 {pages} 页，超过 {_QUERY_MAX_PAGES} 页上限，结果不完整，请在前台访客网页核对",
                    )
                if row_count == 0:
                    break
                if pages is not None:
                    if page_num >= pages:
                        break
                elif total is not None:
                    if row_count is not None:
                        if seen_rows >= total:
                            break
                    elif len(combined) >= total or not page_visits:
                        break
                else:
                    effective_size = page_size if page_size and page_size > 0 else _QUERY_PAGE_SIZE
                    count = row_count if row_count is not None else len(page_visits)
                    if count < effective_size or (page_num > 1 and len(combined) == before):
                        break
            else:
                raise SiteError(
                    "query_incomplete",
                    f"访客查询超过 {_QUERY_MAX_PAGES} 页上限，结果不完整，请在前台访客网页核对",
                )
        return list(combined.values())

    def _query(self, day: str, headless: bool = True) -> tuple[Any, list[Visit]]:
        page = self._browser(headless)
        if headless and self._headers is not None and getattr(page, "url", None) == self.list_url:
            try:
                return page, self._query_pages(page, self._headers, day)
            except SiteError as exc:
                if exc.code not in ("login_required", "query_not_json"):
                    raise
                self._headers = None
        self._headers = self._load_list(page)
        return page, self._query_pages(page, self._headers, day)

    def visits(self, day: str) -> list[Visit]:
        return self._query(day)[1]

    # ── Printing ─────────────────────────────────────────────────────────────

    @staticmethod
    def _rows_with(page, text: str) -> list:
        rows = page.locator("tr")
        return [rows.nth(i) for i in range(rows.count()) if rows.nth(i).get_by_text(text, exact=True).count()]

    def _guest_row(self, page, visit: Visit):
        rows = [r for r in self._rows_with(page, visit.name)
                if not visit.phone_tail or visit.phone_tail in r.inner_text(timeout=1000)]
        if len(rows) > 1:
            raise SiteError("visitor_ambiguous", "预约里有同名且手机号尾号相同的访客，不能自动打印")
        return rows[0] if rows else None

    def _open_guest_row(self, page, visit: Visit):
        """Booking row → its "查看" detail → the guest's own row."""
        if not visit.booking_code:
            raise SiteError("booking_code_missing", "查询结果缺少预约编号，无法定位访客")
        deadline = time.monotonic() + 5.0
        bookings = self._rows_with(page, visit.booking_code)
        while not bookings and time.monotonic() < deadline:
            page.wait_for_timeout(200)
            bookings = self._rows_with(page, visit.booking_code)
        if len(bookings) != 1:
            raise SiteError("booking_row_missing", "访客列表里找不到唯一的对应预约，请检查列表筛选条件")
        bookings[0].get_by_text("查看", exact=True).click(timeout=5000)
        for _ in range(10):
            row = self._guest_row(page, visit)
            if row is not None:
                return row
            page.wait_for_timeout(500)
        raise SiteError("visitor_row_missing", "打开了预约详情，但找不到这位访客")

    def print_badge(self, visit: Visit, printer: str, day: str) -> tuple[str, bool, str]:
        """Click "打印访客贴" for `visit`; report what the site and printer did.

        Returns (site_status, submitted, printer_problem). `submitted` means the
        print page ran window.print(), i.e. the badge was handed to Windows —
        that is the success signal. The site's visitor status is only recorded:
        it flips when the guest actually walks in, which is later than the
        badge, and waiting for it delayed every receipt.
        """
        use_printer(printer)
        problem = printer_problem(printer)
        if problem:
            raise SiteError("printer_unavailable", f"打印机{problem}，请前台检查后再打")
        page = self._browser(headless=False)
        self._headers = self._load_list(page)
        row = self._open_guest_row(page, visit)
        if NOT_ADMITTED not in row.inner_text(timeout=1000):
            raise SiteError("status_not_printable", "访客已不是未入场状态，没有打印")
        action = row.get_by_text("打印访客贴", exact=True)
        if not action.count():
            raise SiteError("print_action_missing", "页面上没有“打印访客贴”操作")
        before = set(self._context.pages)
        before_jobs = queued_job_ids(printer)
        action.click(timeout=5000)
        submitted = self._wait_print_submitted(page, before)
        # Record where the site put the visitor, but do not wait for 已入场.
        status = self._refreshed_status(page, visit, day, seconds=2)
        # The page said it printed; the spooler is what can still say otherwise.
        # Only a job this attempt queued is evidence about this badge.
        problem = printer_problem(printer) or queued_job_problem(printer, before_jobs)
        for extra in set(self._context.pages) - before:
            try:
                extra.close()
            except Exception:
                pass
        return status, submitted, problem

    def _wait_print_submitted(self, page, before: set, seconds: float = 45) -> bool:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pages = [p for p in self._context.pages if not p.is_closed() and p not in before] + [page]
            for candidate in pages:
                try:
                    if candidate.evaluate("window.__badgePrint || 'idle'") in ("submitted", "complete"):
                        return True
                except Exception:
                    continue
            page.wait_for_timeout(200)
        return False

    def _status_from_api(self, page, visit: Visit, day: str) -> str | None:
        if not day or self._headers is None:
            return None
        try:
            visits = self._query_pages(page, self._headers, day)
        except Exception:
            return None
        key = (visit.visit_id, visit.name, visit.phone_tail)
        for candidate in visits:
            if (candidate.visit_id, candidate.name, candidate.phone_tail) == key:
                return candidate.status
        return None

    def _refreshed_status(self, page, visit: Visit, day: str = "", seconds: float = 15) -> str:
        """Poll until the visitor's status moves after printing.

        Query the live JSON API first to avoid full-page reloads; fall back to
        reloading the DOM if the API check fails or does not confirm quickly.
        """
        status = ""
        deadline = time.monotonic() + seconds
        api_attempts = 0
        use_api = bool(day and self._headers is not None)
        while time.monotonic() < deadline:
            if use_api and api_attempts < 6:
                api_attempts += 1
                api_status = self._status_from_api(page, visit, day)
                if api_status is not None:
                    status = api_status
                    if status in (ADMITTED, LEFT):
                        return status
                    page.wait_for_timeout(500)
                    continue
                use_api = False
            try:
                page.reload(wait_until="domcontentloaded")
                row = self._guest_row(page, visit) or self._open_guest_row(page, visit)
                text = row.inner_text(timeout=2000)
                status = next((s for s in (ADMITTED, LEFT, NOT_ADMITTED) if s in text), "")
            except Exception:
                status = ""
            if status in (ADMITTED, LEFT):
                return status
            page.wait_for_timeout(1500)
        return status


if __name__ == "__main__":
    # `python visitor_site.py pages <profile>`: the driver lists pages over SSH,
    # outside the desktop session; ASCII JSON, whatever the console code page.
    if sys.argv[1:2] == ["pages"]:
        print("VISITOR_PAGES:" + json.dumps(recent_pages(Path(sys.argv[2]))))
