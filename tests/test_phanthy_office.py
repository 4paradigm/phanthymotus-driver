"""visitor_badge driver: card contract, async print over ACP, visit matching.

No SSH, no Windows and no Edge: the front desk is faked at FrontDesk.job, and
the Windows-side matching/parsing is exercised as plain functions.
"""

from __future__ import annotations

import importlib.util
import sys
import threading
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "phanthy" / "office"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))   # for `common`


def _load(name: str, path: Path):
    # Loaded by file and registered under its import name, without putting the
    # driver directory on sys.path: several drivers have a device.py, and other
    # tests' bare `import device` must not find this one.
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


frontdesk = _load("frontdesk", DRIVER / "frontdesk.py")
visitor_site = _load("visitor_site", DRIVER / "windows" / "visitor_site.py")
device = _load("visitor_badge_device", DRIVER / "device.py")
worker = _load("visitor_badge_worker", DRIVER / "windows" / "worker.py")


CONFIG = {"host": "10.0.0.5", "user": "desk", "password": "pw", "page_url": "https://visit.example/list"}


@pytest.fixture
def plugin(monkeypatch):
    calls, completions = [], []
    done = threading.Event()

    def fake_job(self, job, version, timeout):
        assert version == device.PACKAGE_VERSION
        calls.append(job)
        return plugin.reply(job)

    def fake_acp(action_id, status, result):
        completions.append((action_id, status, result))
        done.set()

    monkeypatch.setattr(frontdesk.FrontDesk, "job", fake_job)
    monkeypatch.setattr(device, "_acp_complete", fake_acp)
    plugin = device.VisitorBadgePlugin({})
    plugin.dispatch("config", dict(CONFIG))
    plugin.calls, plugin.completions, plugin.done = calls, completions, done
    plugin.reply = lambda job: {"ok": True}
    return plugin


def test_card_contract():
    definition = device.VisitorBadgePlugin({}).get_tool()
    assert definition["name"] == "visitor_badge" and definition["type"] == "actuator"
    schema = definition["inputSchema"]
    assert schema["x-completion"]["actions"] == ["print"]
    # The front-desk PC is the channel, so list/print do not wait on speech.
    assert schema["x-resource"] == "frontdesk_pc"
    assert set(schema["x-action-params"]) >= {"list", "print"}
    assert schema["x-action-params"]["list"]["params"] == ["status"]
    assert schema["properties"]["status"]["enum"] == ["未入场", "已入场", "已离场", "all"]
    # Detect is the settings dialog's 检测 button, not a card action: listed, it
    # showed in the action dropdown and was offered to the agent.
    assert "detect" not in schema["properties"]["action"]["enum"]
    assert "detect" not in schema["x-action-params"]
    assert "detect" not in {o["const"] for o in schema["properties"]["action"]["oneOf"]}
    assert "setup" not in schema["x-action-params"]   # installing is the driver's business
    config = definition["configSchema"]
    assert config["properties"]["password"]["x-sensitive"] is True
    # The page is picked from what the front desk reports, after the connection is saved.
    assert set(config["required"]) == {"host", "user", "password"}
    assert config["properties"]["page_url"]["oneOf"] == config["properties"]["printer"]["oneOf"] == []
    # Nothing is detected on its own; the form says how to get choices.
    assert "点右边的「检测」" in config["properties"]["page_url"]["description"]


def test_stop_returns_idle_lifecycle_state(plugin):
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    assert plugin.dispatch("info", {}) == {"state": "ready"}
    assert plugin.dispatch("stop", {}) == {"state": "idle"}


def _form(plugin):
    props = plugin.get_tool()["configSchema"]["properties"]
    return {k: v["oneOf"] for k, v in props.items() if "oneOf" in v}, props["page_url"]["description"]


def _front_desk(monkeypatch, printers, pages):
    monkeypatch.setattr(frontdesk.FrontDesk, "printers", lambda self: printers)
    monkeypatch.setattr(frontdesk.FrontDesk, "pages", lambda self, version: pages)


def test_nothing_reaches_the_front_desk_until_detect_is_run(plugin, monkeypatch):
    monkeypatch.setattr(frontdesk.FrontDesk, "printers", lambda self: pytest.fail("contacted"))
    plugin.get_tool()
    assert plugin.calls == []


def test_page_and_printer_are_chosen_from_what_detect_found(plugin, monkeypatch):
    _front_desk(monkeypatch, [{"name": "QL-820NWB", "default": False, "offline": False},
                              {"name": "Microsoft Print to PDF", "default": True, "offline": False}],
                [{"url": "https://visit.example/#/visitor/list", "title": "访客列表"}])
    result = plugin.dispatch("detect", {})
    assert result["status"] == "ok" and result["printers"] == ["QL-820NWB", "Microsoft Print to PDF"]
    choices, note = _form(plugin)
    assert choices["printer"] == [{"const": "QL-820NWB", "title": "QL-820NWB"},
                                  {"const": "Microsoft Print to PDF", "title": "Microsoft Print to PDF（系统默认）"}]
    # The saved page stays selectable even though this round did not see it.
    assert choices["page_url"] == [
        {"const": "https://visit.example/#/visitor/list", "title": "访客列表 — https://visit.example/#/visitor/list"},
        {"const": CONFIG["page_url"], "title": f"{CONFIG['page_url']}（当前设置，本次未找到）"}]
    assert "找到 2 台打印机、1 个网页" in note
    # The settings dialog's 检测 button applies these in place (x-options-action).
    assert result["options"] == choices and result["help"]["page_url"] == note
    assert plugin.get_tool()["configSchema"]["properties"]["page_url"]["x-options-action"] == "detect"
    assert plugin.calls == [{"action": "login", "page_url": ""}]   # the window to change the page in

    plugin.dispatch("config", {"host": "10.0.0.6"})
    choices, note = _form(plugin)
    assert choices["printer"] == [] and "还没检测" in note


def test_detect_installs_first_then_opens_the_login_window(plugin, monkeypatch):
    plugin.dispatch("config", {"page_url": ""})
    installed = threading.Event()
    monkeypatch.setattr(frontdesk.FrontDesk, "printers", lambda self: [])
    monkeypatch.setattr(frontdesk.FrontDesk, "install", lambda self, *a, **k: installed.wait(5))

    def pages(self, version):
        if not installed.is_set():
            raise frontdesk.FrontDeskError("not_installed", "")
        return []

    monkeypatch.setattr(frontdesk.FrontDesk, "pages", pages)
    result = plugin.dispatch("detect", {})
    assert result["status"] == "error" and "正在安装" in result["message"] and "请稍后再试" not in result["message"]
    assert "正在安装" in _form(plugin)[1]
    installed.set()
    plugin._installer.join(5)
    result = plugin.dispatch("detect", {})
    assert result["status"] == "ok" and "已在前台电脑打开 Edge" in result["message"]
    assert plugin.calls == [{"action": "login", "page_url": ""}]


@pytest.mark.parametrize("code", ["auth_failed", "unreachable"])
def test_detect_shows_why_the_front_desk_cannot_be_reached(plugin, monkeypatch, code):
    def fail(self):
        raise frontdesk.FrontDeskError(code, "说明" + code)

    monkeypatch.setattr(frontdesk.FrontDesk, "printers", fail)
    result = plugin.dispatch("detect", {})
    assert result["status"] == "error" and result["message"].endswith("说明" + code)
    assert "说明" + code in _form(plugin)[1]


def test_detect_needs_the_connection_settings():
    result = device.VisitorBadgePlugin({}).dispatch("detect", {})
    assert result["code"] == "not_configured"


def test_list_needs_a_chosen_page(plugin):
    plugin.dispatch("config", {"page_url": ""})
    assert plugin.dispatch("list", {})["code"] == "not_configured" and plugin.calls == []


def test_recent_pages_reads_the_edge_history_newest_first(tmp_path):
    import sqlite3

    (tmp_path / "Default").mkdir()
    db = sqlite3.connect(tmp_path / "Default" / "History")
    db.execute("CREATE TABLE urls (url TEXT, title TEXT, last_visit_time INTEGER)")
    db.executemany("INSERT INTO urls VALUES (?, ?, ?)", [
        ("https://visit.example/#/visitor/list", "访客列表", 3),
        ("https://visit.example/#/login", "登录", 4),
        ("edge://newtab/", "", 5),
        ("https://visit.example/#/home", None, 2)])
    db.commit()
    db.close()
    assert visitor_site.recent_pages(tmp_path) == [
        {"url": "https://visit.example/#/visitor/list", "title": "访客列表"},
        {"url": "https://visit.example/#/home", "title": ""}]
    assert visitor_site.recent_pages(tmp_path / "missing") == []


def test_open_tabs_come_first_and_survive_a_history_that_lost_them(tmp_path):
    # The front desk's history held only the first page: Edge was killed before
    # writing the rest. The tabs open in the login window are read live instead.
    import http.server
    import json as _json

    # The same page in three tabs: Edge restores the old tabs each time it is
    # reopened and opens the page once more, and each 检测 listed it again.
    targets = [{"type": "page", "url": "https://visit.example/#/visitor/list", "title": "访客列表"},
               {"type": "page", "url": "https://visit.example/#/visitor/list", "title": "访客列表"},
               {"type": "page", "url": "https://visit.example/#/visitor/list", "title": "访客列表"},
               {"type": "page", "url": "https://visit.example/#/login", "title": "登录"},
               {"type": "service_worker", "url": "https://visit.example/sw.js"},
               {"type": "page", "url": "edge://newtab/", "title": ""}]

    class DevTools(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            body = _json.dumps(targets if self.path == "/json/list" else []).encode()
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), DevTools)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        (tmp_path / "DevToolsActivePort").write_text(f"{server.server_port}\n/devtools/browser/x\n")
        assert visitor_site.recent_pages(tmp_path) == [
            {"url": "https://visit.example/#/visitor/list", "title": "访客列表"}]
    finally:
        server.shutdown()
    # Port file left behind by a closed window: nothing to read, no error.
    assert visitor_site.open_pages(tmp_path) == []


def test_config_reports_adapter_ok_once_the_connection_is_complete():
    plugin = device.VisitorBadgePlugin({})
    assert plugin.dispatch("config", {"host": "10.0.0.5"})["adapter_ok"] is False
    # No page yet, and still ok: Agent Core blocks every action, detect included,
    # on adapter_ok false — and detect is how the page gets chosen.
    no_page = {k: v for k, v in CONFIG.items() if k != "page_url"}
    assert plugin.dispatch("config", no_page)["adapter_ok"] is True


def test_print_needs_configuration_before_going_async():
    result = device.VisitorBadgePlugin({}).dispatch("print", {"name": "张三"})
    assert result["code"] == "not_configured"


def test_print_completes_over_acp_with_the_settings_it_was_accepted_with(plugin):
    gate = threading.Event()
    plugin.reply = lambda job: (gate.wait(5), {"ok": True, "name": job["name"], "host": "李四"})[1]
    accepted = plugin.dispatch("print", {"name": "张三", "host": "李四"})
    assert accepted["status"] == "printing"
    plugin.dispatch("config", {"printer": "Brother"})   # must not redirect the accepted job
    assert plugin.dispatch("print", {"name": "王五"})["code"] == "busy"
    gate.set()
    assert plugin.done.wait(5)
    action_id, status, result = plugin.completions[0]
    assert action_id == accepted["action_id"] and status == "completed"
    assert result == {"status": "printed", "name": "张三", "host": "李四"}
    assert plugin.calls[0] == {"action": "print", "name": "张三", "host": "李四",
                               "page_url": CONFIG["page_url"], "printer": ""}


def test_print_failure_reaches_the_agent_with_the_worker_reason(plugin):
    plugin.reply = lambda job: {"ok": False, "code": "already_admitted", "error": "已经入场"}
    plugin.dispatch("print", {"name": "张三"})
    assert plugin.done.wait(5)
    _, status, result = plugin.completions[0]
    assert status == "error" and result["code"] == "already_admitted"
    assert plugin.dispatch("print", {"name": "张三"})["status"] == "printing"   # busy flag released


def test_list(plugin):
    plugin.reply = lambda job: {"ok": True, "date": "2026-11-24", "visits": [{"name": "张三"}]}
    assert plugin.dispatch("list", {}) == {"status": "listed", "date": "2026-11-24", "count": 1,
                                           "visits": [{"name": "张三"}]}
    assert "status" not in plugin.calls[0]


def test_list_passes_status_filter_and_rejects_invalid_status(plugin):
    plugin.reply = lambda job: {"ok": True, "date": "2026-11-24", "visits": [{"name": "李四", "status": "已入场"}]}
    assert plugin.dispatch("list", {"status": "invalid"})["code"] == "bad_args"
    assert plugin.calls == []
    res = plugin.dispatch("list", {"status": "已入场"})
    assert res["status"] == "listed" and plugin.calls[-1]["status"] == "已入场"
    res_all = plugin.dispatch("list", {"status": "all"})
    assert res_all["status"] == "listed" and plugin.calls[-1]["status"] == "all"


def test_worker_list_filters_by_status():
    rows = [
        visitor_site.Visit(visit_id="1", name="甲", visit_time="2026-12-04 10:00", status=visitor_site.NOT_ADMITTED),
        visitor_site.Visit(visit_id="2", name="乙", visit_time="2026-12-04 09:30", status=visitor_site.ADMITTED),
        visitor_site.Visit(visit_id="3", name="丙", visit_time="2026-12-04 09:00", status=visitor_site.LEFT),
    ]

    class FakeSite:
        list_url = CONFIG["page_url"]

        def visits(self, day):
            return rows

        def close(self):
            pass

    w = worker.Worker()
    w._site = FakeSite()
    assert [v["name"] for v in w.run({"action": "list", "page_url": CONFIG["page_url"]})["visits"]] == ["甲"]
    assert [v["name"] for v in w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "已入场"})["visits"]] == ["乙"]
    assert [v["name"] for v in w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "已离场"})["visits"]] == ["丙"]
    assert [v["name"] for v in w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "all"})["visits"]] == ["丙", "乙", "甲"]
    with pytest.raises(visitor_site.SiteError) as bad:
        w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "bad"})
    assert bad.value.code == "bad_args"


def _paginated_site(tmp_path, pages_by_num):
    import json as _json

    requested = []

    class _QueryPage:
        def evaluate(self, _script, args):
            _url, body, _headers = args
            requested.append(body["pageNum"])
            payload = pages_by_num[body["pageNum"]]
            return {"status": 200, "url": _url, "text": _json.dumps(payload, ensure_ascii=False)}

    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._browser = lambda headless=True: _QueryPage()
    site._load_list = lambda page: {"authorization": "Bearer test"}
    return site, requested


def _booking(code, guest_id, name, visit_time, status_code):
    return {
        "code": code,
        "bookingPerson": "HR",
        "visitStartDate": visit_time,
        "visitorStatus": status_code,
        "visitGuestVOList": [{"id": guest_id, "visitorName": name, "visitorPhone": "13800001234"}],
    }


def test_worker_list_paginates_and_finds_status_beyond_page_one(tmp_path):
    pages = {
        1: {"data": {"pages": 3, "total": 4, "list": [
            _booking("B1", "g1", "一页甲", "2026-12-04 09:00", "0"),
            _booking("B2", "g2", "一页乙", "2026-12-04 09:30", "0"),
        ]}},
        2: {"data": {"pages": 3, "total": 4, "list": [
            # Duplicate from page 1 is deduplicated; admitted guest appears only past page 1.
            _booking("B2", "g2", "一页乙", "2026-12-04 09:30", "0"),
            _booking("B3", "g3", "二页丙", "2026-12-04 10:00", "1"),
        ]}},
        3: {"data": {"pages": 3, "total": 4, "list": [
            _booking("B4", "g4", "三页丁", "2026-12-04 10:30", "2"),
        ]}},
    }
    site, requested = _paginated_site(tmp_path, pages)
    w = worker.Worker()
    w._site = site

    admitted = w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "已入场"})
    assert [v["name"] for v in admitted["visits"]] == ["二页丙"]
    assert requested == [1, 2, 3]

    requested.clear()
    left = w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "已离场"})
    assert [v["name"] for v in left["visits"]] == ["三页丁"]
    assert requested == [1, 2, 3]

    requested.clear()
    everyone = w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "all"})
    assert [v["name"] for v in everyone["visits"]] == ["一页甲", "一页乙", "二页丙", "三页丁"]
    assert requested == [1, 2, 3]


def test_visitor_site_paginates_with_total_only_and_with_page_size_fallback(tmp_path):
    # Server caps page size below 100 and reports total without pages.
    total_only_pages = {
        1: {"data": {"total": 3, "list": [
            _booking("B1", "g1", "甲", "2026-12-04 09:00", "0"),
            _booking("B2", "g2", "乙", "2026-12-04 09:30", "0"),
        ]}},
        2: {"data": {"total": 3, "list": [
            _booking("B3", "g3", "丙", "2026-12-04 10:00", "1"),
        ]}},
    }
    site, requested = _paginated_site(tmp_path, total_only_pages)
    assert [v.name for v in site.visits("2026-12-04")] == ["甲", "乙", "丙"]
    assert requested == [1, 2]

    # Neither pages nor total: follow pageSize and stop on partial page.
    fallback_pages = {
        1: {"data": {"pageSize": 2, "list": [
            _booking("B1", "g1", "甲", "2026-12-04 09:00", "0"),
            _booking("B2", "g2", "乙", "2026-12-04 09:30", "0"),
        ]}},
        2: {"data": {"pageSize": 2, "list": [
            _booking("B3", "g3", "丙", "2026-12-04 10:00", "1"),
        ]}},
    }
    site2, requested2 = _paginated_site(tmp_path, fallback_pages)
    assert [v.name for v in site2.visits("2026-12-04")] == ["甲", "乙", "丙"]
    assert requested2 == [1, 2]

    # Server ignores pageNum and repeats page 1 with no pages/total: stops on page 2.
    repeating_page = {"data": {"pageSize": 1, "list": [
        _booking("B1", "g1", "甲", "2026-12-04 09:00", "0"),
    ]}}
    site3, requested3 = _paginated_site(tmp_path, {1: repeating_page, 2: repeating_page, 3: repeating_page})
    assert [v.name for v in site3.visits("2026-12-04")] == ["甲"]
    assert requested3 == [1, 2]


def test_visitor_site_rejects_incomplete_query_beyond_max_pages(tmp_path):
    # Metadata explicitly reports more than _QUERY_MAX_PAGES (50): fail instead of silently truncating.
    too_many_pages = {
        1: {"data": {"pages": 51, "total": 5100, "list": [
            _booking("B1", "g1", "甲", "2026-12-04 09:00", "0"),
        ]}},
    }
    site, requested = _paginated_site(tmp_path, too_many_pages)
    w = worker.Worker()
    w._site = site
    with pytest.raises(visitor_site.SiteError) as exc:
        w.run({"action": "list", "page_url": CONFIG["page_url"], "status": "all"})
    assert exc.value.code == "query_incomplete"
    assert requested == [1]

    # Without `pages` metadata, hitting the 50-page cap while `total` is still unmet also raises query_incomplete.
    pages_over_cap = {
        n: {"data": {"total": 51, "list": [
            _booking(f"B{n}", f"g{n}", f"访客{n}", "2026-12-04 09:00", "0"),
        ]}}
        for n in range(1, visitor_site._QUERY_MAX_PAGES + 2)
    }
    site2, requested2 = _paginated_site(tmp_path, pages_over_cap)
    with pytest.raises(visitor_site.SiteError) as exc2:
        site2.visits("2026-12-04")
    assert exc2.value.code == "query_incomplete"
    assert len(requested2) == visitor_site._QUERY_MAX_PAGES


def test_warm_headless_visits_reuses_headers_and_recovers_on_expired_auth(tmp_path):
    import json as _json

    loads, auth_seen = [], []
    responses = iter([
        {"status": 200, "url": CONFIG["page_url"],
         "text": _json.dumps({"data": {"pages": 1, "list": [_booking("B1", "g1", "甲", "2026-12-04 09:00", "0")]}})},
        {"status": 200, "url": CONFIG["page_url"],
         "text": _json.dumps({"data": {"pages": 1, "list": [_booking("B2", "g2", "乙", "2026-12-04 09:30", "1")]}})},
        {"status": 401, "url": CONFIG["page_url"], "text": "{}"},
        {"status": 200, "url": CONFIG["page_url"],
         "text": _json.dumps({"data": {"pages": 1, "list": [_booking("B3", "g3", "丙", "2026-12-04 10:00", "0")]}})},
    ])

    class _WarmPage:
        url = CONFIG["page_url"]

        def evaluate(self, _script, args):
            _url, _body, headers = args
            auth_seen.append(headers["authorization"])
            return next(responses)

    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._browser = lambda headless=True: _WarmPage()
    site._load_list = lambda page: (loads.append("load"), {"authorization": f"Bearer tok-{len(loads)}"})[1]

    assert [v.name for v in site.visits("2026-12-04")] == ["甲"]
    assert [v.name for v in site.visits("2026-12-04")] == ["乙"]
    assert len(loads) == 1, "warm second read should reuse captured headers without reloading the SPA"
    assert auth_seen == ["Bearer tok-1", "Bearer tok-1"]

    # Expired auth triggers a single reload to refresh headers and succeeds.
    assert [v.name for v in site.visits("2026-12-04")] == ["丙"]
    assert len(loads) == 2
    assert auth_seen == ["Bearer tok-1", "Bearer tok-1", "Bearer tok-1", "Bearer tok-2"]


def test_refreshed_status_confirms_via_api_without_reloading_page(tmp_path):
    import json as _json

    reloads, waits = [], []
    api_replies = iter([
        {"data": {"pages": 1, "list": [_booking("B1", "g1", "张三", "2026-12-04 09:00", "0")]}},
        {"data": {"pages": 1, "list": [_booking("B1", "g1", "张三", "2026-12-04 09:00", "1")]}},
    ])

    class _PrintPage:
        def evaluate(self, _script, args):
            _url, _body, _headers = args
            return {"status": 200, "url": _url, "text": _json.dumps(next(api_replies), ensure_ascii=False)}

        def reload(self, **_):
            reloads.append("reload")

        def wait_for_timeout(self, ms):
            waits.append(ms)

    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._headers = {"authorization": "Bearer test"}
    visit = visitor_site.Visit(visit_id="g1", name="张三", phone_tail="1234", booking_code="B1",
                               status=visitor_site.NOT_ADMITTED)
    assert site._refreshed_status(_PrintPage(), visit, "2026-12-04") == visitor_site.ADMITTED
    assert reloads == [], "API confirmation should avoid full-page reloads"
    assert waits == [500]


def test_switching_headless_to_visible_skips_close_profile_edge_unless_launch_fails(edge, tmp_path, monkeypatch):
    launched, _ = edge
    close_calls = []
    monkeypatch.setattr(visitor_site, "close_profile_edge", lambda profile: close_calls.append(profile))
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._browser(headless=True)
    assert len(close_calls) == 1
    site._browser(headless=False)
    assert len(close_calls) == 1, "switching from own closed context should skip extra PowerShell scan"
    assert [c.headless for c in launched] == [True, False]

    # If the profile lock lingers on switch, fall back to close_profile_edge and retry once.
    real_launch = site._pw.chromium.launch_persistent_context
    attempts = {"n": 0}

    def flaky_launch(*args, **kwargs):
        attempts["n"] += 1
        if attempts["n"] == 1:
            raise RuntimeError("profile locked")
        return real_launch(*args, **kwargs)

    monkeypatch.setattr(site._pw.chromium, "launch_persistent_context", flaky_launch)
    site._browser(headless=True)
    assert attempts["n"] == 2 and len(close_calls) == 2


def test_run_job_script_is_ascii_only():
    script = (DRIVER / "windows" / "run_job.ps1").read_text(encoding="ascii")
    assert "Start-Sleep -Milliseconds 100" in script


def test_a_missing_or_old_front_desk_is_installed_then_the_job_runs(plugin, monkeypatch):
    installs = []
    monkeypatch.setattr(frontdesk.FrontDesk, "install",
                        lambda self, package, version, timeout=900: installs.append(version))
    answers = iter([frontdesk.FrontDeskError("not_installed", "x"),
                    {"ok": True, "date": "2026-11-24", "visits": []}])

    def reply(job):
        answer = next(answers)
        if isinstance(answer, Exception):
            raise answer
        return answer

    plugin.reply = reply
    assert plugin.dispatch("list", {})["status"] == "listed"
    assert installs == [device.PACKAGE_VERSION] and len(plugin.calls) == 2


def test_list_does_not_outwait_a_first_install(plugin, monkeypatch):
    release = threading.Event()
    monkeypatch.setattr(frontdesk.FrontDesk, "install", lambda self, *a, **k: release.wait(5))
    monkeypatch.setattr(plugin, "_list_timeout_s", 20.5)   # leaves 0.5 s to wait on the install
    plugin.reply = lambda job: (_ for _ in ()).throw(frontdesk.FrontDeskError("not_installed", "x"))
    assert plugin.dispatch("list", {})["code"] == "preparing"
    release.set()


def test_login_required_opens_the_login_window_and_says_so(plugin):
    plugin.reply = lambda job: {"ok": True} if job["action"] == "login" else \
        {"ok": False, "code": "login_required", "error": "访客系统需要登录"}
    result = plugin.dispatch("list", {})
    assert result["code"] == "login_required" and "前台" in result["error"]
    assert [c["action"] for c in plugin.calls] == ["list", "login"]


def test_no_second_job_when_the_worker_already_opened_the_login_window(plugin):
    """Each job is an SSH round trip plus a scheduled-task start; the logged-out
    answer was slow partly because it took two."""
    plugin.reply = lambda job: {"ok": False, "code": "login_required", "error": "访客系统需要登录",
                                "login_window": True}
    result = plugin.dispatch("list", {})
    assert result["code"] == "login_required"
    assert [c["action"] for c in plugin.calls] == ["list"]


def _visit(name, status, host="李四", tail="1234"):
    return visitor_site.Visit(visit_id=name + status, name=name, host=host, status=status, phone_tail=tail)


def test_choose_visit():
    waiting, admitted = visitor_site.NOT_ADMITTED, visitor_site.ADMITTED
    assert worker.choose([_visit("张三", waiting)], "张三", "").name == "张三"
    with pytest.raises(visitor_site.SiteError) as ambiguous:
        worker.choose([_visit("张三", waiting), _visit("张三", waiting, host="王五")], "张三", "")
    assert ambiguous.value.code == "visitor_ambiguous"
    assert worker.choose([_visit("张三", waiting), _visit("张三", waiting, host="王五")], "张三", "王").host == "王五"
    with pytest.raises(visitor_site.SiteError) as done:
        worker.choose([_visit("张三", admitted)], "张三", "")
    assert done.value.code == "already_admitted"
    with pytest.raises(visitor_site.SiteError) as missing:
        worker.choose([_visit("张三", waiting)], "赵六", "")
    assert missing.value.code == "visitor_not_found"


def test_extract_visits_inherits_booking_fields_and_keeps_only_the_phone_tail():
    payload = {"data": {"list": [{
        "code": "B001", "bookingPerson": "李四", "visitStartDate": "2026-11-24 10:00", "visitorStatus": "0",
        "visitGuestVOList": [{"id": "g1", "visitorName": "张三", "visitorPhone": "13800001234"}],
    }]}}
    [visit] = visitor_site.extract_visits(payload)
    assert (visit.name, visit.host, visit.visit_time, visit.status, visit.booking_code, visit.phone_tail) == \
        ("张三", "李四", "2026-11-24 10:00", "未入场", "B001", "1234")


def test_frontdesk_rejects_incomplete_connection_settings():
    with pytest.raises(frontdesk.FrontDeskError) as error:
        frontdesk.FrontDesk("10.0.0.5; rm -rf /", "desk", "pw")
    assert error.value.code == "not_configured"


def test_frontdesk_job_reads_the_result_marker(monkeypatch, tmp_path):
    desk = frontdesk.FrontDesk("10.0.0.5", "desk", "pw", known_hosts=str(tmp_path / "known_hosts"))
    monkeypatch.setattr(desk, "_run", lambda argv, timeout: b"noise\r\nVISITOR_RESULT:eyJvayI6IHRydWV9\r\n")
    assert desk.job({"action": "list"}, "v1", 10) == {"ok": True}


@pytest.mark.parametrize("stderr,code", [
    ("Permission denied, please try again.", "auth_failed"),
    ("ssh: connect to host 10.0.0.5 port 22: Connection timed out", "unreachable"),
    ("WARNING: REMOTE HOST IDENTIFICATION HAS CHANGED!", "host_key_changed"),
    ("VISITOR_NOT_INSTALLED", "not_installed"),
    ("VISITOR_TIMEOUT task=Running At C:/ProgramData/VisitorBadge/app/run_job.ps1:20", "worker_timeout"),
])
def test_ssh_failures_become_actionable_codes(stderr, code):
    assert frontdesk._explain(stderr).code == code


def test_powershell_error_records_read_as_text():
    raw = ('#< CLIXML\r\n<Objs Version="1.1.0.1"><S S="Error">&amp; : The term \'C:\\x\\python.exe\' is not '
           'recognized_x000D__x000A_</S><S S="Error">VISITOR_NOT_ADMIN_x000D__x000A_</S></Objs>').encode()
    text = frontdesk._text(raw)
    assert text == "& : The term 'C:\\x\\python.exe' is not recognized VISITOR_NOT_ADMIN"
    assert frontdesk._explain(text).code == "not_admin"


def test_a_marker_on_stdout_wins_over_powershell_noise_on_stderr(monkeypatch, tmp_path):
    # Seen on the front desk: a not-installed check exits 2 with its marker on
    # stdout while PowerShell writes a CLIXML progress record to stderr.
    desk = frontdesk.FrontDesk("10.0.0.5", "desk", "pw", known_hosts=str(tmp_path / "known_hosts"))
    done = frontdesk.subprocess.CompletedProcess(
        [], 2, stdout=b"VISITOR_NOT_INSTALLED\r\n",
        stderr=b'#< CLIXML <Objs Version="1.1.0.1"><Obj S="progress" RefId="0"></Obj></Objs>')
    monkeypatch.setattr(frontdesk.subprocess, "run", lambda *a, **k: done)
    with pytest.raises(frontdesk.FrontDeskError) as exc:
        desk.pages("v1")
    assert exc.value.code == "not_installed"


def test_worker_stays_while_the_login_window_is_open(monkeypatch, tmp_path):
    # Edge started from the scheduled task dies with it, so the worker must
    # not exit while the operator is still logging in.
    checks = iter([True, True, False])
    monkeypatch.setattr(worker, "DATA", tmp_path)
    monkeypatch.setattr(worker, "JOBS", tmp_path / "jobs")
    monkeypatch.setattr(worker, "IDLE_EXIT_S", 0)
    monkeypatch.setattr(worker, "login_window_open", lambda profile: next(checks, False))
    monkeypatch.setattr(worker, "capture_login_state", lambda profile: True)
    monkeypatch.setattr(worker.time, "sleep", lambda s: None)
    clock = iter(range(0, 10**6, 3))
    monkeypatch.setattr(worker.time, "monotonic", lambda: next(clock))
    stdout, stderr = sys.stdout, sys.stderr
    try:
        assert worker.main() == 0
    finally:
        sys.stdout.close()
        sys.stdout, sys.stderr = stdout, stderr
    assert next(checks, "done") == "done"



def _run_worker_loop(monkeypatch, tmp_path, ticks, login_open):
    """Run worker.main() with no jobs; return how many clock reads it took."""
    reads = []
    monkeypatch.setattr(worker, "DATA", tmp_path)
    monkeypatch.setattr(worker, "JOBS", tmp_path / "jobs")
    monkeypatch.setattr(worker, "login_window_open", lambda profile: login_open)
    monkeypatch.setattr(worker, "capture_login_state", lambda profile: True)
    monkeypatch.setattr(worker.time, "sleep", lambda s: None)
    clock = iter(ticks)
    monkeypatch.setattr(worker.time, "monotonic", lambda: reads.append(1) or next(clock))
    stdout, stderr = sys.stdout, sys.stderr
    try:
        assert worker.main() == 0
    finally:
        sys.stdout.close()
        sys.stdout, sys.stderr = stdout, stderr
    return len(reads)


def test_an_old_worker_no_longer_stays_warm(monkeypatch, tmp_path):
    # Past WARM_LIFE_S a worker leaves after the short idle, not the 90 s one,
    # so a login window is opened by a fresh worker with its full wait ahead.
    monkeypatch.setattr(worker, "WARM_LIFE_S", 0)
    assert _run_worker_loop(monkeypatch, tmp_path, range(0, 10**6, 20), login_open=False) == 2


def test_the_worker_leaves_before_the_task_limit_even_during_a_login(monkeypatch, tmp_path):
    monkeypatch.setattr(worker, "MAX_LIFE_S", 30)
    monkeypatch.setattr(worker, "LOGIN_WAIT_S", 10**6)
    reads = _run_worker_loop(monkeypatch, tmp_path, range(0, 10**6, 3), login_open=True)
    assert reads == len(range(0, 30 + 1, 3))   # clock reads 0, 3, ..., 30: leaves at the cap

# ── Windows side: which Edge a job opens ─────────────────────────────────────

class _FakePage:
    def __init__(self, url="about:blank"):
        self.url, self.closed = url, False

    def is_closed(self):
        return self.closed

    def on(self, *_):
        pass

    remove_listener = on

    def goto(self, url, **_):
        return None   # the url stays wherever the fake was told it lands

    def reload(self, **_):
        return None


class _FakeContext:
    def __init__(self, headless, landing):
        self.headless, self.pages, self.closed = headless, [_FakePage(landing)], False
        self.cookies, self.scripts = [], []

    def add_init_script(self, script=None, **_):
        self.scripts.append(script)

    def add_cookies(self, cookies):
        self.cookies.extend(cookies)

    def storage_state(self):
        return {"cookies": list(self.cookies), "origins": []}

    def new_page(self):
        self.pages.append(_FakePage())
        return self.pages[-1]

    def close(self):
        self.closed = True


@pytest.fixture
def edge(monkeypatch):
    """A fake Playwright that records every Edge launched on the profile."""
    import types
    launched = []
    state = {"landing": "https://visit.example/list"}

    def launch(profile, headless, **_):
        launched.append(_FakeContext(headless, state["landing"]))
        return launched[-1]

    connected = []

    def connect(url):
        browser = types.SimpleNamespace(contexts=[_FakeContext(False, state["landing"])],
                                        close=lambda: None)
        connected.append((url, browser))
        return browser

    state["connected"] = connected
    pw = types.SimpleNamespace(chromium=types.SimpleNamespace(
        launch_persistent_context=launch, connect_over_cdp=connect), stop=lambda: None)
    api = types.ModuleType("playwright.sync_api")
    api.sync_playwright = lambda: types.SimpleNamespace(start=lambda: pw)
    api.TimeoutError = TimeoutError
    monkeypatch.setitem(sys.modules, "playwright", types.ModuleType("playwright"))
    monkeypatch.setitem(sys.modules, "playwright.sync_api", api)
    monkeypatch.setattr(visitor_site, "close_profile_edge", lambda _profile: None)
    monkeypatch.setattr(visitor_site, "login_window_open", lambda _profile: False)
    monkeypatch.setattr(visitor_site, "capture_login_state", lambda _profile: False)
    return launched, state


def test_reading_visits_never_shows_a_window(edge, tmp_path):
    """Not logged in: the check must not open the login page in a visible
    window — the login job then closed it for the plain login window, so the
    front desk saw the login page open, vanish and open again."""
    launched, state = edge
    state["landing"] = "https://visit.example/login?redirect=list"
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    with pytest.raises(visitor_site.SiteError) as exc:
        site.visits("2026-11-25")
    assert exc.value.code == "login_required"
    assert [c.headless for c in launched] == [True]


def test_only_printing_opens_edge_on_the_desktop(edge, tmp_path):
    launched, _ = edge
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._browser()
    site._browser()
    assert [c.headless for c in launched] == [True], "a second read reuses the headless Edge"
    site._browser(headless=False)
    assert [c.headless for c in launched] == [True, False]
    assert launched[0].closed, "the profile is freed before the visible Edge takes it"
    site._browser(headless=False)
    assert len(launched) == 2


def test_install_makes_edge_print_to_the_windows_default_printer():
    """The printer setting works by switching the Windows default; Edge only
    follows it with this policy, otherwise it reuses the last printer."""
    script = (DRIVER / "windows" / "install.ps1").read_text(encoding="ascii")   # PS 5.1: ASCII only
    assert "SOFTWARE\\Policies\\Microsoft\\Edge" in script
    assert "'PrintPreviewUseSystemDefaultPrinter' -PropertyType DWord -Value 1" in script


def test_a_print_reads_headless_first_and_only_then_opens_a_window(monkeypatch):
    """worker.run's order is what keeps a logged-out print from flashing the
    login page: `visits()` (headless) has to come before `print_badge()`."""
    events = []
    monkeypatch.setattr(worker, "open_for_login", lambda profile, url: events.append("login_window"))

    class FakeSite:
        list_url = CONFIG["page_url"]

        def visits(self, day):
            events.append("visits")
            raise visitor_site.SiteError("login_required", "访客系统需要登录")

        def print_badge(self, *_):
            events.append("print_badge")

        def close(self):
            pass

    w = worker.Worker()
    w._site = FakeSite()
    with pytest.raises(visitor_site.SiteError) as exc:
        w.run({"action": "print", "page_url": CONFIG["page_url"], "name": "张三"})
    assert exc.value.code == "login_required"
    assert events == ["visits", "login_window"], "a logged-out print must stop before the visible Edge opens"


def test_a_logged_out_job_opens_the_login_window_itself(monkeypatch):
    opened = []
    monkeypatch.setattr(worker, "open_for_login", lambda profile, url: opened.append(url))

    class LoggedOut:
        list_url = CONFIG["page_url"]

        def visits(self, day):
            raise visitor_site.SiteError("login_required", "访客系统需要登录")

        def close(self):
            pass

    w = worker.Worker()
    w._site = LoggedOut()
    with pytest.raises(visitor_site.SiteError) as exc:
        w.run({"action": "list", "page_url": CONFIG["page_url"]})
    assert exc.value.code == "login_required" and exc.value.login_window
    assert opened == [CONFIG["page_url"]]
    assert w._site is None, "the headless Edge must let go of the profile first"


def test_a_late_redirect_to_login_is_noticed_without_the_search_button_wait(edge, tmp_path, monkeypatch):
    """A single-page app: DOMContentLoaded fires on the list URL, and its router
    moves to the login page a moment later. The old check looked once, missed
    it, then waited out the search-button click (3-5 s)."""
    launched, _ = edge
    redirect_after = {"n": 3}

    def wait_for_timeout(self, ms):
        redirect_after["n"] -= 1
        if redirect_after["n"] == 0:
            self.url = "https://visit.example/#/login"

    monkeypatch.setattr(_FakePage, "wait_for_timeout", wait_for_timeout, raising=False)
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    with pytest.raises(visitor_site.SiteError) as exc:
        site.visits("2026-11-25")   # _FakePage has no get_by_role: reaching the button wait would fail differently
    assert exc.value.code == "login_required"
    assert redirect_after["n"] == 0


# ── Keeping the visitor-system login across Edge restarts ────────────────────

def _jwt(exp: int) -> str:
    import base64
    import json
    body = base64.urlsafe_b64encode(json.dumps({"exp": exp}).encode()).decode().rstrip("=")
    return f"header.{body}.signature"


def test_a_session_token_cookie_gets_the_jwts_expiry():
    """The site's login is a session cookie; closing Edge used to discard it."""
    exp = 4_000_000_000
    state = {"cookies": [{"name": "token", "value": _jwt(exp), "expires": -1}], "origins": []}
    visitor_site._persist_login_cookies(state, now=1_700_000_000)
    assert state["cookies"][0]["expires"] == exp


def test_an_opaque_session_cookie_still_outlives_the_edge_window():
    state = {"cookies": [{"name": "JSESSIONID", "value": "opaque", "expires": -1}], "origins": []}
    visitor_site._persist_login_cookies(state, now=1_700_000_000)
    assert state["cookies"][0]["expires"] == 1_700_000_000 + 24 * 60 * 60


def test_a_logged_out_window_never_overwrites_the_saved_login(tmp_path):
    exp = 4_000_000_000
    saved = {"cookies": [{"name": "token", "value": _jwt(exp), "expires": exp}], "origins": []}
    assert visitor_site._write_login_state(tmp_path, saved) is True
    assert visitor_site._write_login_state(tmp_path, {"cookies": [], "origins": []}) is False
    assert visitor_site._logged_in(visitor_site.json.loads(
        visitor_site._state_file(tmp_path).read_text(encoding="utf-8")))


def test_every_automation_launch_replays_the_saved_login(edge, tmp_path):
    launched, _ = edge
    exp = 4_000_000_000
    token = _jwt(exp)
    state = {"cookies": [{"name": "token", "value": token, "domain": "visit.example", "path": "/",
                          "expires": exp, "httpOnly": True, "secure": True, "sameSite": "Lax"}],
             "origins": [{"origin": "https://visit.example", "localStorage": {"token": token}}]}
    visitor_site._state_file(tmp_path).write_text(visitor_site.json.dumps(state), encoding="utf-8")
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    site._browser()
    assert launched[0].cookies[0]["name"] == "token"
    assert any("localStorage" in (script or "") for script in launched[0].scripts)


def test_re_detecting_leaves_an_open_login_window_alone(monkeypatch):
    opened = []
    monkeypatch.setattr(worker, "login_window_open", lambda _profile: True)
    monkeypatch.setattr(worker, "open_for_login", lambda _profile, url: opened.append(url))
    assert worker.Worker().run({"action": "login", "page_url": CONFIG["page_url"]}) == {"ok": True}
    assert opened == [], "re-detecting must not replace the operator's open window"


def test_a_job_reuses_the_open_login_window_instead_of_closing_it(edge, tmp_path, monkeypatch):
    launched, state = edge
    (tmp_path / "DevToolsActivePort").write_text("9222\n")
    monkeypatch.setattr(visitor_site, "login_window_open", lambda _profile: True)
    monkeypatch.setattr(visitor_site, "close_profile_edge",
                        lambda _profile: pytest.fail("must not close the operator's window"))
    visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)._browser()
    assert [url for url, _ in state["connected"]] == ["http://127.0.0.1:9222"]
    assert launched == [], "the open window is reused, not replaced"
    # The print-page hook must be installed on the reused window too, or
    # __badgePrint never exists and every print waits out the submit timeout.
    browser = state["connected"][0][1]
    assert any("__badgePrint" in (script or "") for script in browser.contexts[0].scripts)


def test_the_documented_login_snapshot_path_is_the_real_one(tmp_path):
    assert visitor_site._state_file(tmp_path) == tmp_path / "auth_state.json"
    assert "data/edge-profile/auth_state.json" in (DRIVER / "README.md").read_text(encoding="utf-8")


def test_install_locks_down_the_plaintext_login_snapshot():
    # The snapshot is an unencrypted JWT; only the interactive account and the
    # built-in System/Administrators SIDs may read it, even after an upgrade.
    script = (DRIVER / "windows" / "install.ps1").read_text(encoding="ascii")
    assert "icacls" in script
    assert "S-1-5-18" in script and "S-1-5-32-544" in script
    assert "VISITOR_STATE_ACL_FAILED" in script


def test_a_login_captured_while_the_window_is_open_is_replayed_later(edge, monkeypatch, tmp_path):
    """The operator logs in, then the window ends with the task before any job:
    the idle loop must have snapshotted it, or the next job is logged out."""
    launched, _ = edge
    profile = tmp_path / "edge-profile"
    for name, value in (("PROFILE", profile), ("DATA", tmp_path), ("JOBS", tmp_path / "jobs"),
                        ("IDLE_EXIT_S", 0)):
        monkeypatch.setattr(worker, name, value)
    monkeypatch.setattr(worker.time, "sleep", lambda s: None)
    clock = iter(range(0, 10**6, 3))
    monkeypatch.setattr(worker.time, "monotonic", lambda: next(clock))
    checks = iter([True, True, False])   # window open, still open, then gone
    monkeypatch.setattr(worker, "login_window_open", lambda p: next(checks, False))
    exp = 4_000_000_000
    token = _jwt(exp)
    captured = []

    def capture(target):
        captured.append(target)
        target.mkdir(parents=True, exist_ok=True)
        visitor_site._state_file(target).write_text(visitor_site.json.dumps(
            {"cookies": [{"name": "token", "value": token, "domain": "visit.example",
                          "path": "/", "expires": exp}], "origins": []}))

    monkeypatch.setattr(worker, "capture_login_state", capture)
    stdout, stderr = sys.stdout, sys.stderr
    try:
        assert worker.main() == 0
    finally:
        sys.stdout.close()
        sys.stdout, sys.stderr = stdout, stderr
    assert captured, "a login window that ends with the task must be snapshotted"
    visitor_site.VisitorSite(CONFIG["page_url"], profile)._browser()
    assert launched[-1].cookies[0]["name"] == "token"


def test_the_login_window_is_its_own_persistent_kiosk_print_task():
    install = (DRIVER / "windows" / "install.ps1").read_text(encoding="ascii")
    assert "Visitor Login Window" in install and "login_window.ps1" in install
    window = (DRIVER / "windows" / "login_window.ps1").read_text(encoding="ascii")
    assert "--kiosk-printing" in window and "--remote-debugging-port=0" in window


def test_capture_login_state_saves_a_logged_in_window(monkeypatch, tmp_path):
    """The CDP handoff the bot flagged: capture must write a usable snapshot."""
    import types
    (tmp_path / "DevToolsActivePort").write_text("9222\n")
    exp = 4_000_000_000
    token = _jwt(exp)
    captured = {"cookies": [{"name": "token", "value": token, "domain": "visit.example",
                             "path": "/", "expires": exp}], "origins": []}

    class FakeContext:
        def storage_state(self):
            return captured

    class FakeBrowser:
        contexts = [FakeContext()]

        def close(self):
            pass

    pw = types.SimpleNamespace(chromium=types.SimpleNamespace(connect_over_cdp=lambda url: FakeBrowser()),
                               stop=lambda: None)
    api = types.ModuleType("playwright.sync_api")
    api.sync_playwright = lambda: types.SimpleNamespace(start=lambda: pw)
    monkeypatch.setitem(sys.modules, "playwright", types.ModuleType("playwright"))
    monkeypatch.setitem(sys.modules, "playwright.sync_api", api)

    assert visitor_site.capture_login_state(tmp_path) is True
    saved = visitor_site.json.loads(visitor_site._state_file(tmp_path).read_text(encoding="utf-8"))
    assert visitor_site._logged_in(saved)


def test_capture_login_state_ignores_a_missing_or_bad_devtools_port(tmp_path):
    assert visitor_site.capture_login_state(tmp_path) is False   # no DevToolsActivePort
    (tmp_path / "DevToolsActivePort").write_text("not-a-port\n")
    assert visitor_site.capture_login_state(tmp_path) is False


# ── Print result: the print page, plus the Windows printer/queue ─────────────

def _ps(returncode=0, stdout="", stderr=""):
    import types
    return types.SimpleNamespace(returncode=returncode, stdout=stdout, stderr=stderr)


def test_printer_problem_only_reports_explicit_errors(monkeypatch):
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|0|0"))
    assert visitor_site.printer_problem("QL") == ""          # unknown/healthy passes
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="True|0|0"))
    assert visitor_site.printer_problem("QL") == "离线"
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|4|0"))
    assert visitor_site.printer_problem("QL") == "缺纸"
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|0|2"))
    assert visitor_site.printer_problem("QL") == ""           # PrinterStatus 2 = Unknown
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|0|4"))
    assert visitor_site.printer_problem("QL") == ""           # PrinterStatus 4 = Printing
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|0|7"))
    assert visitor_site.printer_problem("QL") == "离线"       # PrinterStatus 7 = Offline
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="False|0|11"))
    assert visitor_site.printer_problem("QL") == "不可用"     # PrinterStatus 11 = Not Available
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="missing"))
    assert visitor_site.printer_problem("QL") == "“QL”没有安装"


def test_queued_job_problem_reports_stuck_spool_jobs(monkeypatch):
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="7|0\n"))
    assert visitor_site.queued_job_problem("QL") == ""
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="7|64\n"))
    assert visitor_site.queued_job_problem("QL") == "缺纸"
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="7|16\n"))   # Printing, not an error
    assert visitor_site.queued_job_problem("QL") == ""


def test_printer_checks_read_the_numeric_wmi_properties(monkeypatch):
    # PrinterState is deprecated with a different numbering (11 = Printing) and
    # JobStatus is free text; reading either silently disables the checks.
    scripts = []
    monkeypatch.setattr(visitor_site, "_powershell",
                        lambda script, **k: scripts.append(script) or _ps(stdout="False|0|3"))
    visitor_site.printer_problem("Q[L]")
    visitor_site.queued_job_problem("Q[L]")
    visitor_site.queued_job_ids("Q[L]")
    joined = "\n".join(scripts)
    assert "PrinterStatus" in joined and "PrinterState" not in joined
    assert "StatusMask" in joined and "JobStatus" not in joined
    assert "-like" not in joined and joined.count("StartsWith('Q[L], '") == 2


def test_queued_job_problem_ignores_jobs_that_were_already_there(monkeypatch):
    monkeypatch.setattr(visitor_site, "_powershell", lambda *a, **k: _ps(stdout="7|64\n8|0\n"))
    assert visitor_site.queued_job_problem("QL", {7}) == ""   # old paper-out job ignored
    assert visitor_site.queued_job_problem("QL", set()) == "缺纸"


def _worker_printing(site_status, submitted, problem):
    visit = visitor_site.Visit("V1", "张三", host="李四", status=visitor_site.NOT_ADMITTED)

    class FakeSite:
        list_url = CONFIG["page_url"]

        def visits(self, day):
            return [visit]

        def print_badge(self, v, printer, day):
            return site_status, submitted, problem

        def close(self):
            pass

    w = worker.Worker()
    w._site = FakeSite()
    return lambda: w.run({"action": "print", "page_url": CONFIG["page_url"], "name": "张三"})


def test_print_succeeds_on_the_print_page_before_the_visit_is_admitted():
    result = _worker_printing(visitor_site.NOT_ADMITTED, True, "")()
    assert result["ok"] is True and result["site_status"] == visitor_site.NOT_ADMITTED


def test_print_falls_back_to_an_already_admitted_visit():
    assert _worker_printing(visitor_site.ADMITTED, False, "")()["ok"] is True


def test_a_printer_problem_fails_even_when_the_page_submitted():
    result = _worker_printing(visitor_site.NOT_ADMITTED, True, "缺纸")()
    assert result["ok"] is False and result["code"] == "printer_unavailable"
    assert "缺纸" in result["error"]


def test_no_receipt_and_no_admission_is_unconfirmed():
    result = _worker_printing(visitor_site.NOT_ADMITTED, False, "")()
    assert result["ok"] is False and result["code"] == "print_unconfirmed"


def test_the_completion_timeout_matches_the_bounded_print_deadline():
    plugin = device.VisitorBadgePlugin({})
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-completion"]["timeout"] == device.PRINT_DEADLINE_S == 120
    # The job ends at PRINT_JOB_S, FrontDesk.job adds 15 s for SSH, and the
    # ACP POST gets the rest: the whole budget must fit the barrier.
    assert device.PRINT_JOB_S + 15 + 5 <= device.PRINT_DEADLINE_S - 10


def test_an_expired_login_snapshot_is_removed(tmp_path):
    state = {"cookies": [{"name": "token", "value": _jwt(1_000_000_000), "expires": 1_000_000_000}],
             "origins": []}
    visitor_site._state_file(tmp_path).write_text(visitor_site.json.dumps(state))
    visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)._restore_login_state()
    assert not visitor_site._state_file(tmp_path).exists()


def test_an_exhausted_print_deadline_is_not_extended():
    now = device.time.monotonic()
    with pytest.raises(device.FrontDeskError) as exc:
        device._remaining(now - 1, 120)
    assert exc.value.code == "timeout"
    assert 29 <= device._remaining(now + 30, 120) <= 30


def test_print_badge_returns_the_post_print_printer_problem(monkeypatch, tmp_path):
    import types
    site = visitor_site.VisitorSite(CONFIG["page_url"], tmp_path)
    monkeypatch.setattr(visitor_site, "use_printer", lambda name: None)
    problems = iter(["", "缺纸"])          # before: fine, after: paper out
    monkeypatch.setattr(visitor_site, "printer_problem", lambda name="": next(problems))
    monkeypatch.setattr(visitor_site, "queued_job_ids", lambda name="": set())
    monkeypatch.setattr(visitor_site, "queued_job_problem", lambda name="", ignore=frozenset(): "")

    class Row:
        def inner_text(self, timeout=0):
            return "未入场"

        def get_by_text(self, text, exact=False):
            class Action:
                def count(self):
                    return 1

                def click(self, timeout=0):
                    pass

            return Action()

    monkeypatch.setattr(site, "_browser", lambda headless=False: object())
    monkeypatch.setattr(site, "_load_list", lambda page: {})
    monkeypatch.setattr(site, "_open_guest_row", lambda page, visit: Row())
    monkeypatch.setattr(site, "_wait_print_submitted", lambda page, before: True)
    monkeypatch.setattr(site, "_refreshed_status", lambda page, visit, day="", seconds=0: "未入场")
    site._context = types.SimpleNamespace(pages=[])
    visit = visitor_site.Visit("V1", "张三", status=visitor_site.NOT_ADMITTED)
    assert site.print_badge(visit, "QL", "2026-12-15") == ("未入场", True, "缺纸")
