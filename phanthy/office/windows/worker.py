"""Run visitor-badge jobs in the front-desk user's desktop session.

An SSH session has no desktop, so Edge cannot be shown or print from it.
`run_job.ps1` (called over SSH) drops a `<id>.request.json` into data/jobs and
starts the "Visitor Badge Worker" scheduled task, which runs this script in the
interactive session.  It answers every pending request with `<id>.result.json`,
then lingers a few seconds for late requests (longer while a login window is
open) and exits — nothing listens on the network.

Job: {"action": "list" | "print" | "login", "page_url", "printer", "name", "host", "status"}
Result: {"ok": true, ...} or {"ok": false, "code", "error"}
"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from datetime import date
from pathlib import Path

from visitor_site import (ADMITTED, LEFT, NOT_ADMITTED, STATUSES, SiteError, Visit, VisitorSite,
                          capture_login_state, login_window_open, open_for_login, timings)


BASE = Path(__file__).resolve().parent
DATA = BASE / "data"
JOBS = DATA / "jobs"
PROFILE = DATA / "edge-profile"
IDLE_EXIT_S = 90
# A job that used the visible window leaves the worker idle sooner. The window
# itself no longer closes with the worker: the login task owns it.
VISIBLE_IDLE_EXIT_S = 10
# Only a young worker stays warm. An old one leaves after a short idle, so the
# next job starts a fresh one and gets the full login wait below.
WARM_LIFE_S = 2 * 60
# The login window lives in its own task and survives the worker, but the worker
# stays while it is open to keep re-snapshotting it — up to this long.
LOGIN_WAIT_S = 15 * 60
# While that window is open, re-snapshot it now and then: the operator may sign
# in at any moment.
LOGIN_CAPTURE_S = 15
# install.ps1 stops the worker task after 20 minutes. Leave between jobs while
# there is still room for the longest one (a print: at most 90 s, PRINT_JOB_S).
MAX_LIFE_S = 17 * 60


def choose(visits: list[Visit], name: str, host: str) -> Visit:
    """The single visit `name` (and `host`, if given) refers to, or SiteError."""
    matches = [v for v in visits if v.name == name and (not host or host in v.host)]
    waiting = [v for v in matches if v.status == NOT_ADMITTED]
    if len(waiting) == 1:
        return waiting[0]
    if len(waiting) > 1:
        raise SiteError("visitor_ambiguous", f"今天有多位叫“{name}”的未入场访客，请告诉我被访人是谁")
    if any(v.status in (ADMITTED, LEFT) for v in matches):
        # Also the answer when a retried print already went through.
        raise SiteError("already_admitted", f"“{name}”今天已经入场，访客贴打过了")
    raise SiteError("visitor_not_found", f"今天的未入场访客里没有“{name}”" + (f"（被访人 {host}）" if host else ""))


class Worker:
    def __init__(self):
        self._site: VisitorSite | None = None

    def site(self, page_url: str) -> VisitorSite:
        if self._site is None or self._site.list_url != page_url:
            self.close()
            self._site = VisitorSite(page_url, PROFILE)
        return self._site

    def close(self) -> None:
        if self._site is not None:
            self._site.close()
            self._site = None

    def run(self, job: dict) -> dict:
        try:
            return self._run(job)
        except SiteError as exc:
            if exc.code == "login_required" and job.get("action") in ("list", "print"):
                # Open the login window in this same job. Leaving it to a second
                # job from the robot cost another SSH round trip, scheduled-task
                # start and process scan before the window appeared.
                self.close()
                open_for_login(PROFILE, str(job.get("page_url") or ""))
                exc.login_window = True
            raise

    def _run(self, job: dict) -> dict:
        action = job.get("action")
        page_url = str(job.get("page_url") or "")
        today = date.today().isoformat()
        if action == "login":
            if self._site is not None:
                # Release the automation connection; the operator's window is a
                # separate browser and stays open.
                self.close()
            # Never restart a window that is already open: the operator may be
            # mid-sign-in, and the fields they typed must not be thrown away.
            if not login_window_open(PROFILE):
                open_for_login(PROFILE, page_url)
            return {"ok": True}
        if action == "list":
            wanted = str(job.get("status") or NOT_ADMITTED).strip() or NOT_ADMITTED
            all_visits = self.site(page_url).visits(today)
            if wanted == "all":
                visits = list(all_visits)
            elif wanted in STATUSES:
                visits = [v for v in all_visits if v.status == wanted]
            else:
                raise SiteError("bad_args", f"不支持的访客状态筛选：{wanted}")
            visits.sort(key=lambda v: (v.visit_time, v.name))
            return {"ok": True, "date": today, "visits": [v.public() for v in visits]}
        if action == "print":
            site = self.site(page_url)
            visit = choose(site.visits(today), str(job.get("name") or "").strip(), str(job.get("host") or "").strip())
            status, submitted, problem = site.print_badge(visit, str(job.get("printer") or ""), today)
            if problem:
                # The badge may or may not have come out; the front desk has to
                # check the printer before deciding whether to print again.
                return {"ok": False, "code": "printer_unavailable",
                        "error": f"打印机{problem}；贴可能已出也可能没出，请前台核对，不要直接重打"}
            if submitted:
                return {"ok": True, "name": visit.name, "host": visit.host, "site_status": status}
            if status in (ADMITTED, LEFT):
                return {"ok": True, "name": visit.name, "host": visit.host, "site_status": status}
            return {"ok": False, "code": "print_unconfirmed",
                    "error": "已点击打印，但没有收到打印页回执；请到前台核对打印机，不要直接重打"}
        raise SiteError("bad_action", f"不支持的动作：{action}")


def main() -> int:
    JOBS.mkdir(parents=True, exist_ok=True)
    log = DATA / "worker.log"
    if log.exists() and log.stat().st_size > 5 * 1024 * 1024:
        os.replace(log, log.with_suffix(".log.1"))
    sys.stdout = sys.stderr = log.open("a", encoding="utf-8", buffering=1)
    worker = Worker()
    started_at = time.monotonic()
    idle_since = started_at
    next_login_check = 0.0
    next_capture = 0.0
    try:
        while True:
            now = time.monotonic()
            age = now - started_at
            if age >= MAX_LIFE_S:
                break
            idle = now - idle_since
            visible_site = worker._site is not None and not worker._site._headless
            idle_limit = VISIBLE_IDLE_EXIT_S if visible_site or age >= WARM_LIFE_S else IDLE_EXIT_S
            if idle >= idle_limit and now >= next_login_check:
                if idle >= LOGIN_WAIT_S:
                    break
                if not login_window_open(PROFILE):
                    break
                # Keep a snapshot while we wait for the operator. The login
                # window outlives this task, but it can still be closed or
                # killed (an upgrade stops it), and the snapshot is what a
                # freshly launched automation Edge restores the login from.
                if now >= next_capture:
                    capture_login_state(PROFILE)
                    next_capture = now + LOGIN_CAPTURE_S
                next_login_check = now + 5
            pending = sorted(JOBS.glob("*.request.json"), key=lambda p: p.stat().st_mtime)
            if not pending:
                time.sleep(0.05)
                continue
            request = pending[0]
            job_id = request.name.removesuffix(".request.json")
            job: dict = {}
            started = time.monotonic()
            timings.reset()
            try:
                job = json.loads(request.read_text(encoding="utf-8-sig"))
                result = worker.run(job)
            except SiteError as exc:
                result = {"ok": False, "code": exc.code, "error": str(exc)}
                if getattr(exc, "login_window", False):
                    result["login_window"] = True
            except Exception as exc:
                traceback.print_exc()
                result = {"ok": False, "code": "automation_error", "error": str(exc)[:300]}
            finally:
                request.unlink(missing_ok=True)
            print(f"{time.strftime('%F %T')} {job_id[:8]} {job.get('action')} ok={result['ok']} "
                  f"{result.get('code', '')} {time.monotonic() - started:.1f}s {timings.report()}")
            out = JOBS / f"{job_id}.result.json"
            tmp = out.with_suffix(".tmp")
            tmp.write_text(json.dumps(result, ensure_ascii=False), encoding="utf-8")
            os.replace(tmp, out)
            idle_since = time.monotonic()
    finally:
        worker.close()
        # Best effort: save a login made since the last snapshot, so the next
        # automation Edge can restore it even if the login window is closed.
        try:
            if login_window_open(PROFILE):
                capture_login_state(PROFILE)
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
