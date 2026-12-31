"""Unit tests for the QarmBot ArmCafe cloud coffee driver."""

from __future__ import annotations

import hashlib
import json
import sys
import threading
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common.vendor_runtime import DriverBundle, marked_strings
from qarmbot.armcafe.coffee_client import CoffeeApiClient, CoffeeApiError, compute_md5_sign
from qarmbot.armcafe.coffee_plugin import CoffeeBusyError, CoffeePlugin


@pytest.fixture(autouse=True)
def _legacy_free_mode_default(monkeypatch):
    """Legacy pre-payment ArmCafe unit tests exercise unpaid brew paths (payment gate tested separately)."""
    monkeypatch.setenv("ARMCAFE_PAYMENT_REQUIRED", "0")


def test_main_binds_mcp_to_loopback(monkeypatch):
    from qarmbot.armcafe import main

    calls = []
    monkeypatch.setattr(main, "validate_acp_config", lambda: None)
    monkeypatch.setattr(main, "run_driver", lambda *args, **kwargs: calls.append(kwargs))
    main.main()
    assert calls[0]["listen_host"] == "127.0.0.1"


def test_main_warns_about_missing_acp_certificate_and_starts_mcp(monkeypatch, capsys):
    from qarmbot.armcafe import main

    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    starts = []
    monkeypatch.setattr(main, "run_driver", lambda *args, **kwargs: starts.append(kwargs))
    main.main()
    assert len(starts) == 1
    assert "ACP unavailable at startup" in capsys.readouterr().out


@pytest.mark.parametrize(("card", "args"), [
    ("coffee_maker", {"action": "make", "goods_name": "拿铁"}),
    ("coffee_maker", {"action": "make_latte_art", "art_goods_name": "艺术打印拿铁"}),
    ("coffee_maker", {"action": "make_batch", "items": [{"goodsName": "拿铁"}]}),
    ("coffee_ops", {"action": "try_make", "incafe_make_config_id": 101, "ops_password": "ops_pw"}),
])
def test_invalid_acp_certificate_blocks_brew_before_cloud_calls(card, args, tmp_path, monkeypatch):
    cert = tmp_path / "invalid.pem"
    cert.write_text("not a certificate", encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    monkeypatch.setenv("ARMCAFE_OPS_PASSWORD", "ops_pw")
    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    with pytest.raises(ValueError, match="valid AGENT_CORE_CA_CERT"):
        DriverBundle([coffee]).dispatch(card, args)
    assert calls == []
    assert not coffee._order_in_progress


def test_oversized_base64_rejected_before_decode(monkeypatch):
    from qarmbot.armcafe import coffee_client

    def unexpected_decode(*args, **kwargs):
        pytest.fail("Oversized image must be rejected before decoding")

    monkeypatch.setattr(coffee_client.base64, "b64decode", unexpected_decode)
    encoded = "A" * (4 * ((coffee_client.MAX_PRINT_IMAGE_BYTES + 2) // 3) + 4)
    with pytest.raises(ValueError, match="2MB"):
        CoffeeApiClient({}).upload_print_image(image_base64=encoded)


def _available_materials():
    return {"code": 200, "result": {"materialList": [
        {"materialCode": "cup_hot_10oz", "countWay": 30, "cupStatus": 1},
        {"materialCode": "bean_hoppers1", "countWay": 30, "cupStatus": 1},
        {"materialCode": "milk", "remain": 500, "stopThreshold": 5},
    ]}}


def _make_fake_coffee_requester(
    *,
    busy_status: int = 200,
    otd_sequence: list[str] | None = None,
    menu_items: list[dict] | None = None,
    equipments: list[dict] | None = None,
):
    calls: list[tuple[str, dict, dict]] = []
    seq = list(otd_sequence or ["WAIT_MAKE", "MAKING", "SUCCESS"])
    otd_counters: dict[str, int] = {}
    default_menu = menu_items if menu_items is not None else [
        {"makeConfigId": 101, "mcUUID": "mc_latte", "goodsName": "拿铁", "price": 18.0},
        {"makeConfigId": 102, "mcUUID": "mc_amer", "goodsName": "美式", "price": 12.0},
    ]
    default_eqs = equipments if equipments is not None else [{"id": 12, "sn": "CA2-001"}]

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        calls.append((url, dict(payload), dict(headers)))
        if url.endswith("/user/auth/login"):
            return {
                "code": 200,
                "result": {
                    "token": "tok_abc",
                    "corpUUID": "corp_001",
                    "mobile": "13800138000",
                    "expire": 86400,
                },
            }
        if url.endswith("/armCafe/equipment/queryPage"):
            return {"code": 200, "result": {"list": list(default_eqs)}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": list(default_menu)}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": busy_status, "message": "ok"}}
        if url.endswith("/order/place/create"):
            items = []
            idx = 1
            for it in payload.get("items", []):
                for _ in range(int(it.get("count", 1))):
                    items.append({"otdUUID": f"otd_{idx}"})
                    idx += 1
            return {
                "code": 200,
                "result": {
                    "orderCode": "ORD-001",
                    "orderUUID": "ord_uuid_1",
                    "items": items,
                },
            }
        if url.endswith("/order/place/otdstatus"):
            uid = payload["otdUUID"]
            pos = otd_counters.get(uid, 0)
            otd_counters[uid] = pos + 1
            st = seq[min(pos, len(seq) - 1)]
            return {"code": 200, "result": {"otdUUID": uid, "makeState": st}}
        raise AssertionError(f"unexpected url: {url}")

    return requester, calls


def test_driver_yaml_and_tool_schemas_contract():
    driver_yaml = yaml.safe_load((ROOT / "qarmbot/armcafe/driver.yaml").read_text(encoding="utf-8"))
    assert driver_yaml["port"] == 15752
    assert driver_yaml["hardware_provider"] == "qarmbot"
    assert driver_yaml["image_name"] == "qarmbot-armcafe"

    # deploy/service.yml top-level service key must start at column 0 (no leading indentation)
    # so run-pr-image.sh can parse the service name from /deploy/service.yml.
    service_text = (ROOT / "qarmbot/armcafe/deploy/service.yml").read_text(encoding="utf-8")
    first_non_empty = next(line for line in service_text.splitlines() if line.strip() and not line.lstrip().startswith("#"))
    assert first_non_empty == "qarmbot-armcafe:"
    card_pairs = [(c["name"], c["type"]) for c in driver_yaml["cards"]]
    assert card_pairs == [
        ("coffee_maker", "actuator"),
        ("coffee_ops", "actuator"),
    ]

    coffee = CoffeePlugin({}, notify=lambda *_: None)
    assert CoffeePlugin.PREFIX == "coffee"
    bundle = DriverBundle([coffee])
    tools = {t["name"]: t for t in bundle.get_all_tools()}
    assert set(tools.keys()) == {"coffee_maker", "coffee_ops"}

    assert "configSchema" not in tools["coffee_maker"]
    state_props = tools["coffee_ops"]["configSchema"]["properties"]
    assert not tools["coffee_ops"]["configSchema"].get("required")
    assert "base_url" not in state_props
    assert "price_overrides_json" not in state_props
    for sensitive_key in ("account", "password", "corp_uuid", "wxmini_admin_token", "ops_password"):
        assert state_props[sensitive_key].get("x-sensitive") is True
        assert state_props[sensitive_key].get("scope") == "shared"
    assert state_props["ops_password"].get("format") == "password"
    assert "default" not in state_props["ops_password"]
    assert "123456" not in state_props["ops_password"].get("description", "")
    assert "oneOf" in state_props["lang"]
    assert "price_password" not in state_props

    # coffee_maker schema contract.
    maker_schema = tools["coffee_maker"]["inputSchema"]
    assert maker_schema["x-completion"] == {"actions": ["make", "make_latte_art", "make_batch"], "timeout": 630}
    assert maker_schema["x-resource"] == ["coffee_machine"]
    assert maker_schema["properties"]["order_timeout_s"]["maximum"] == 600.0
    assert "限位" in maker_schema["properties"]["order_timeout_s"]["description"]
    assert maker_schema["x-action-params"]["make"]["params"] == ["goods_name", "count", "order_timeout_s"]
    assert "flower" in maker_schema["x-action-params"]["make_latte_art"]["params"]
    assert "print_image_base64" in maker_schema["x-action-params"]["make_latte_art"]["params"]
    assert maker_schema["x-action-params"]["make_batch"]["params"] == ["items", "order_timeout_s"]
    for removed_key in ("equipment_id", "corp_uuid", "lang", "make_config_id"):
        assert removed_key not in maker_schema["properties"]
    assert "oneOf" in maker_schema["properties"]["state"]
    assert "equipments" not in maker_schema["x-action-params"]
    assert "include_sub_corp" not in maker_schema["properties"]
    assert "/opt/phanthy-motus/data/armcafe_uploads" in maker_schema["properties"]["print_image_path"]["description"]
    assert "/opt/phanthy-motus/data/armcafe_uploads" in maker_schema["properties"]["items"]["items"]["properties"]["print_image_path"]["description"]
    assert "price" not in maker_schema["x-action-params"]["make"]["params"]
    assert "price_password" not in maker_schema["x-action-params"]["make"]["params"]
    assert "price" not in maker_schema["properties"]
    assert "price_password" not in maker_schema["properties"]
    assert "price" not in maker_schema["properties"]["items"]["items"]["properties"]

    # coffee_ops schema contract.
    ops_schema = tools["coffee_ops"]["inputSchema"]
    assert "x-is-dangerous" not in ops_schema
    assert ops_schema["x-resource"] == ["coffee_machine"]
    assert ops_schema["x-completion"] == {"actions": ["try_make"], "timeout": 630}
    assert ops_schema["properties"]["order_timeout_s"]["maximum"] == 600.0
    assert "ops_password" in ops_schema["properties"]
    assert ops_schema["properties"]["ops_password"].get("format") == "password"
    for removed_key in ("equipment_id", "corp_uuid", "lang"):
        assert removed_key not in ops_schema["properties"]
    for schema, fields in (
        (maker_schema, ("count", "state")),
        (ops_schema, ("operation", "door_action", "order_operation", "is_welcome", "count_way", "include_sub_corp")),
    ):
        for field in fields:
            prop = schema["properties"][field]
            assert prop["enum"] == [option["const"] for option in prop["oneOf"]]
    assert "confirm" not in ops_schema["properties"]
    assert "confirm_force_close" not in ops_schema["properties"]
    assert "operation" in ops_schema["x-action-params"]["operate"]["params"]
    assert "ops_password" in ops_schema["x-action-params"]["operate"]["params"]
    assert "ops_password" in ops_schema["x-action-params"]["zero_init"]["params"]
    assert "ops_password" in ops_schema["x-action-params"]["unit_door"]["params"]
    assert "ops_password" in ops_schema["x-action-params"]["order_refund"]["params"]
    assert "material_id" in ops_schema["x-action-params"]["material_update_remain"]["params"]
    assert "otd_uuid" in ops_schema["x-action-params"]["order_operate"]["params"]
    assert "print_image_base64" in ops_schema["x-action-params"]["print_image_upload"]["params"]
    assert "/opt/phanthy-motus/data/armcafe_uploads" in ops_schema["properties"]["print_image_path"]["description"]
    assert ops_schema["x-action-params"]["set_price"]["params"] == ["goods_name", "price", "ops_password"]
    assert ops_schema["x-action-params"]["clear_price"]["params"] == ["goods_name", "ops_password"]
    assert "goods_name" in ops_schema["properties"]
    assert ops_schema["properties"]["price"]["minimum"] == 0
    assert "price_password" not in ops_schema["properties"]
    assert ops_schema["properties"]["ops_password"]["x-sensitive"] is True
    assert ops_schema["x-action-params"]["equipments"]["params"] == [
        "include_sub_corp", "page_num", "page_size", "ops_password",
    ]
    for action, spec in ops_schema["x-action-params"].items():
        assert spec["params"].count("ops_password") == int(action not in ("info", "start", "stop"))
    description = tools["coffee_ops"]["description"]
    assert description.startswith("本卡仅限店长或设备运营管理人员使用")
    assert "必须向当前操作者询问运维密码" in description
    for prop_name, prop_def in ops_schema["properties"].items():
        if prop_name != "action":
            assert prop_def.get("description"), f"coffee_ops.{prop_name} missing description"


def test_coffee_md5_signing_and_order_create_unsigned():
    secret = "13800138000"
    params = {"corpUUID": "corp_001", "equipmentId": 12, "state": 1, "ignored": None}
    expected = hashlib.md5(
        f"{secret}&corpUUID=corp_001&equipmentId=12&state=1&{secret}".encode("utf-8")
    ).hexdigest()
    assert compute_md5_sign(params, secret) == expected

    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)
    client.query_menu()
    client.create_order([{"makeConfigId": 101, "mcUUID": "mc_latte", "goodsName": "拿铁", "count": 1, "price": 18.0, "sum": 18.0}])

    menu_call = [c for c in calls if c[0].endswith("/makeConfig/queryList")][0]
    create_call = [c for c in calls if c[0].endswith("/order/place/create")][0]
    assert "sign" in menu_call[1]
    assert "sign" not in create_call[1]


def test_coffee_maker_multi_cup_acp_and_lifecycle():
    requester, _ = _make_fake_coffee_requester(otd_sequence=["WAIT_MAKE", "MAKING", "SUCCESS"])
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_notify(aid: str, status: str, result: dict) -> None:
        completions.append((aid, status, result))
        done.set()

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.02, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_notify)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("coffee_maker", {"action": "start"})["state"] == "ready"
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "ready"

        res = bundle.dispatch(
            "coffee_maker",
            {"action": "make", "items": [{"goodsName": "拿铁", "count": 2}, {"makeConfigId": 102, "count": 1}]},
        )
        assert res["state"] == "running"
        assert res["expected_duration_s"] == 600.0
        assert res["total_cups"] == 3
        assert len(res["otd_uuids"]) == 3
        assert marked_strings(res) == [res["action_id"]]
        coffee.response_sent(res["action_id"])

        assert done.wait(timeout=2.0)
        aid, status, payload = completions[0]
        assert aid == str(res["action_id"])
        assert status == "completed"
        assert payload["total_cups"] == 3
        assert all(v == "SUCCESS" for v in payload["otd_states"].values())

        assert bundle.dispatch("coffee_maker", {"action": "stop"})["state"] == "idle"
        assert bundle.dispatch("coffee_maker", {"action": "info"})["state"] == "idle"
    finally:
        coffee.stop()


def test_cards_share_menu_poller_and_refresh_dropdown_on_start():
    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "menu_poll_interval_s": 60}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    bundle = DriverBundle([coffee])
    try:
        assert bundle.dispatch("coffee_maker", {"action": "start"})["state"] == "ready"
        thread = coffee._menu_poll_thread
        assert thread is not None and thread.is_alive()
        maker = next(t for t in bundle.get_all_tools() if t["name"] == "coffee_maker")
        assert maker["inputSchema"]["properties"]["goods_name"]["enum"] == ["", "拿铁", "美式"]
        assert bundle.dispatch("coffee_ops", {"action": "start"})["state"] == "ready"
        assert coffee._menu_poll_thread is thread
        assert bundle.dispatch("coffee_maker", {"action": "stop"})["state"] == "idle"
        assert not coffee._menu_stop_event.is_set()
        assert bundle.dispatch("coffee_ops", {"action": "stop"})["state"] == "idle"
        thread.join(timeout=2)
        assert not thread.is_alive()
        assert any(url.endswith("/makeConfig/queryList") for url, _, _ in calls)
    finally:
        coffee.stop()


def test_equipment_list_is_available_only_as_a_password_protected_ops_action():
    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "ops_password": "ops_pw"}}
    bundle = DriverBundle([CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))])
    args = {"action": "equipments", "include_sub_corp": 1, "page_num": 2, "page_size": 5}
    with pytest.raises(ValueError, match="unsupported coffee_maker action"):
        bundle.dispatch("coffee_maker", args)
    with pytest.raises(ValueError, match="需要密码"):
        bundle.dispatch("coffee_ops", args)
    assert calls == []
    assert bundle.dispatch("coffee_ops", {**args, "ops_password": "ops_pw"}) == {
        "state": "ok", "count": 1, "equipments": [{"id": 12, "sn": "CA2-001"}],
    }
    url, payload, _ = calls[-1]
    assert url.endswith("/armCafe/equipment/queryPage")
    assert (payload["includeSubCorp"], payload["pageNum"], payload["pageSize"]) == (1, 2, 5)


def test_coffee_maker_stop_preserves_active_order_and_blocks_concurrent_make():
    allow_finish = threading.Event()
    otd_called = threading.Event()
    done = threading.Event()
    completions: list[tuple[str, str, dict]] = []

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 101, "mcUUID": "mc1", "goodsName": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-HOLD", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            otd_called.set()
            if allow_finish.is_set():
                return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "MAKING"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.02}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda a, s, r: (completions.append((a, s, r)), done.set()))
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res["action_id"])
        assert otd_called.wait(timeout=2.0)

        # Stopping coffee_maker card does not drop active order or allow concurrent make.
        assert bundle.dispatch("coffee_maker", {"action": "stop"})["state"] == "idle"
        status_while_active = bundle.dispatch("coffee_maker", {"action": "status"})
        assert status_while_active["active_order"] is not None
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})

        allow_finish.set()
        assert done.wait(timeout=2.0)
        assert completions[0][1] == "completed"
    finally:
        allow_finish.set()
        coffee.stop()


def test_concurrent_coffee_make_rejected_before_network_call():
    entered_is_busy = threading.Event()
    release_is_busy = threading.Event()
    create_calls = []
    done = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            entered_is_busy.set()
            release_is_busy.wait(timeout=2.0)
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 101, "mcUUID": "mc1", "goodsName": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            create_calls.append(payload)
            return {"code": 200, "result": {"orderCode": "ORD-1", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.02}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    bundle = DriverBundle([coffee])
    first_res: dict = {}
    first_err: list[Exception] = []

    def run_first():
        try:
            first_res.update(bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"}))
        except Exception as exc:
            first_err.append(exc)

    t = threading.Thread(target=run_first)
    try:
        t.start()
        assert entered_is_busy.wait(timeout=2.0)
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        release_is_busy.set()
        t.join(timeout=2.0)
        assert not first_err
        assert first_res["state"] == "running"
        coffee.response_sent(first_res["action_id"])
        assert done.wait(timeout=2.0)
        assert len(create_calls) == 1
    finally:
        release_is_busy.set()
        coffee.stop()


def test_coffee_plugin_shutdown_stops_active_order_worker():
    otd_called = threading.Event()
    done = threading.Event()
    completions: list[tuple[str, str, dict]] = []

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 101, "mcUUID": "mc1", "goodsName": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-STOP", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            otd_called.set()
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "MAKING"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.05}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda a, s, r: (completions.append((a, s, r)), done.set()))
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
    coffee.response_sent(res["action_id"])
    assert otd_called.wait(timeout=2.0)

    coffee.stop()
    assert done.wait(timeout=2.0)
    assert completions[0][1] == "cancelled"



def test_sensitive_fields_redacted_in_mcp_responses(monkeypatch):
    requester, _ = _make_fake_coffee_requester()
    secret_url = "https://private-coffee.internal.example/api"
    secret_acc = "secret_user_9999"
    secret_pwd = "super_secret_pwd"
    secret_corp = "corp_secret_uuid_12345"
    secret_wxmini = "wxmini_admin_secret_token_999"
    secret_ops_pwd = "ops_ultra_secret_42"
    monkeypatch.setenv("ARMCAFE_API_BASE_URL", secret_url)
    cfg = {
        "coffee": {
            "account": secret_acc,
            "password": secret_pwd,
            "corp_uuid": secret_corp,
            "wxmini_admin_token": secret_wxmini,
            "ops_password": secret_ops_pwd,
            "equipment_id": 12,
        }
    }
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        for card in ("coffee_maker", "coffee_ops"):
            info = bundle.dispatch(card, {"action": "info"})
            info_dump = json.dumps(info, ensure_ascii=False)
            for secret in (secret_url, secret_acc, secret_pwd, secret_corp, secret_wxmini, secret_ops_pwd):
                assert secret not in info_dump
            if card == "coffee_ops":
                assert info["ops_password_configured"] is True
        cfg_dump = json.dumps(
            bundle.dispatch(
                "coffee_ops",
                {
                    "action": "config",
                    "account": secret_acc,
                    "password": secret_pwd,
                    "wxmini_admin_token": secret_wxmini,
                    "ops_password": secret_ops_pwd,
                },
            ),
            ensure_ascii=False,
        )
        for secret in (secret_url, secret_acc, secret_pwd, secret_corp, secret_wxmini, secret_ops_pwd):
            assert secret not in cfg_dump
    finally:
        coffee.stop()


def test_coffee_cloud_error_body_not_leaked_in_status():
    sentinel = "TOP_SECRET_TOKEN_XYZ\r\nINJECTED"

    def failing_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        raise CoffeeApiError(f"upstream failed: {sentinel}", code=502)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=failing_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        st = bundle.dispatch("coffee_maker", {"action": "status"})
        assert sentinel not in json.dumps(st, ensure_ascii=False)
        assert st["machine"]["message"] == "CoffeeApiError(code=502)"

        menu_st = coffee._refresh_menu()
        assert sentinel not in json.dumps(menu_st, ensure_ascii=False)
        assert menu_st["error"] == "CoffeeApiError(code=502)"
    finally:
        coffee.stop()


def test_shared_config_in_coffee_ops_authenticates_both_cards():
    requester, calls = _make_fake_coffee_requester()
    client = CoffeeApiClient({"coffee": {}}, requester=requester)
    coffee = CoffeePlugin({"coffee": {}}, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        # Unconfigured: both cards refuse start and point to coffee_ops.
        for card in ("coffee_maker", "coffee_ops"):
            with pytest.raises(ValueError, match="coffee_ops"):
                bundle.dispatch(card, {"action": "start"})

        # Configure once via coffee_ops.
        bundle.dispatch(
            "coffee_ops",
            {"action": "config", "account": "u", "password": "p", "equipment_id": 12},
        )

        # Now both cards start seamlessly without re-entering credentials.
        assert bundle.dispatch("coffee_maker", {"action": "start"})["state"] == "ready"
        assert bundle.dispatch("coffee_ops", {"action": "start"})["state"] == "ready"
        # Only one login call needed because token is cached in shared CoffeeApiClient.
        assert sum(1 for u, _, _ in calls if u.endswith("/user/auth/login")) == 1
    finally:
        coffee.stop()


def test_coffee_default_base_url_is_qarmbot(monkeypatch):
    monkeypatch.delenv("ARMCAFE_API_BASE_URL", raising=False)
    client = CoffeeApiClient({})
    assert client.base_url == "https://coffee.qarmbot.cn/api"


def test_coffee_live_menu_schema_resolution_and_make():
    created_orders: list[dict] = []

    def fake_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "tok", "corpUUID": "corp", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [
                    {"id": 3124, "mcUUID": "mc_tulip_latte", "nameCn": "郁金香拿铁", "name": "tulip_latte", "price": 18.5},
                    {"id": 3125, "mcUUID": "mc_americano", "nameCn": "冰美式", "name": "iced_americano", "price": 12.0},
                ],
            }
        if url.endswith("/order/place/create"):
            created_orders.append(payload)
            return {"code": 200, "result": {"orderCode": "ORD-LIVE", "orderUUID": "ou", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.02}}
    done = threading.Event()
    client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch(
            "coffee_maker",
            {
                "action": "make",
                "items": [
                    {"goodsName": "郁金香拿铁", "count": 1},
                    {"name": "iced_americano", "count": 2},
                    {"makeConfigId": 3124, "count": 1},
                ],
            },
        )
        assert res["state"] == "running"
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert len(created_orders) == 1
        assert created_orders[0]["items"] == [
            {"makeConfigId": 3124, "mcUUID": "mc_tulip_latte", "goodsName": "郁金香拿铁", "count": 1, "price": 18.5, "sum": 18.5},
            {"makeConfigId": 3125, "mcUUID": "mc_americano", "goodsName": "冰美式", "count": 2, "price": 12.0, "sum": 24.0},
            {"makeConfigId": 3124, "mcUUID": "mc_tulip_latte", "goodsName": "郁金香拿铁", "count": 1, "price": 18.5, "sum": 18.5},
        ]
        assert created_orders[0]["totalPrice"] == 61.0
    finally:
        coffee.stop()


def test_coffee_equipment_id_auto_discovery_and_config_error():
    query_page_calls = []
    equipment_list = [{"id": 12, "sn": "CA2-TEST-001"}]

    def fake_requester(url, payload, headers, timeout):
        if url.endswith("/user/auth/login"):
            return {
                "code": 200,
                "result": {"token": "tok_auto", "corpUUID": "corp_auto", "mobile": "13800138000", "expire": 86400},
            }
        if url.endswith("/armCafe/equipment/queryPage"):
            query_page_calls.append(payload)
            return {"code": 200, "result": {"list": list(equipment_list)}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200, "equipmentId": payload.get("equipmentId")}}
        return {"code": 200, "result": {}}

    cfg = {"coffee": {"account": "u1", "password": "p1", "equipment_id": 0, "poll_interval_s": 60.0}}
    client = CoffeeApiClient(cfg, requester=fake_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        st1 = bundle.dispatch("coffee_maker", {"action": "status"})
        assert st1["machine"]["status"] == 200
        assert client.equipment_id == 12
        assert len(query_page_calls) == 1

        st2 = bundle.dispatch("coffee_maker", {"action": "status"})
        assert st2["machine"]["status"] == 200
        assert len(query_page_calls) == 1

        equipment_list[:] = [{"id": 12}, {"id": 13}]
        bundle.dispatch("coffee_ops", {"action": "config", "account": "u2", "password": "p2"})
        assert client.equipment_id == 0

        st_multi = bundle.dispatch("coffee_maker", {"action": "status"})
        assert st_multi["machine"]["status"] == 409
        assert st_multi["machine"]["status_label"] == "config_error"
        assert st_multi["machine"]["idle"] is False
        assert st_multi["machine"]["unknown"] is True
        assert st_multi["machine"]["message"] == "CoffeeApiError(code=409)"

        equipment_list[:] = []
        st_none = bundle.dispatch("coffee_maker", {"action": "status"})
        assert st_none["machine"]["status"] == 409
        assert st_none["machine"]["status_label"] == "config_error"
    finally:
        coffee.stop()


def test_dynamic_menu_oneof_dropdown_zero_network_io():
    calls: list[tuple[str, dict]] = []

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        calls.append((url, dict(payload)))
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            if str(payload.get("state", "1")) == "0":
                return {
                    "code": 200,
                    "result": [
                        {"id": 3126, "mcUUID": "mc_mocha", "nameCn": "季节限定摩卡", "price": 22.0, "state": 0},
                    ],
                }
            return {
                "code": 200,
                "result": [
                    {"id": 3124, "mcUUID": "mc_tulip", "nameCn": "郁金香拿铁", "price": 18.5, "state": 1},
                    {"id": 3125, "mcUUID": "mc_amer", "nameCn": "冰美式", "price": 12.0, "state": 1},
                ],
            }
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "menu_poll_interval_s": 60.0}}
    client = CoffeeApiClient(cfg, requester=requester)
    changed = threading.Event()
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None, tools_changed=changed.set)
    bundle = DriverBundle([coffee])
    try:
        # Before menu sync: render a placeholder dropdown with zero network I/O.
        tools_before = {t["name"]: t for t in bundle.get_all_tools()}
        assert "make_config_id" not in tools_before["coffee_maker"]["inputSchema"]["properties"]
        for prop in (
            tools_before["coffee_maker"]["inputSchema"]["properties"]["goods_name"],
            tools_before["coffee_ops"]["inputSchema"]["properties"]["goods_name"],
            tools_before["coffee_ops"]["inputSchema"]["properties"]["incafe_make_config_id"],
        ):
            assert "examples" not in prop
            assert prop["enum"] == [""]
            assert prop["oneOf"] == [{"const": "", "title": "No drinks available"}]
        assert len(calls) == 0

        # Refresh menu in the background cache (syncs on-sale + off-sale for full menu dropdown).
        st = coffee._refresh_menu()
        assert st["count"] == 2
        assert changed.is_set()
        changed.clear()
        coffee._refresh_menu()
        assert not changed.is_set()
        assert sum(
            url.endswith("/makeConfig/queryList") and payload["state"] == 0
            for url, payload in calls
        ) == 1
        calls_after_refresh = len(calls)

        # get_tools() now exposes direct top-level oneOf dropdowns with zero additional network I/O.
        tools_after = {t["name"]: t for t in bundle.get_all_tools()}
        assert len(calls) == calls_after_refresh
        name_prop = tools_after["coffee_maker"]["inputSchema"]["properties"]["goods_name"]
        ops_name_prop = tools_after["coffee_ops"]["inputSchema"]["properties"]["goods_name"]
        try_make_prop = tools_after["coffee_ops"]["inputSchema"]["properties"]["incafe_make_config_id"]
        assert name_prop["examples"] == ["郁金香拿铁", "冰美式"]
        assert ops_name_prop["examples"] == ["3124", "3125", "3126"]
        assert try_make_prop["examples"] == [3124, 3125]
        assert "anyOf" not in name_prop
        assert "anyOf" not in ops_name_prop
        assert "anyOf" not in try_make_prop
        name_oneof = name_prop["oneOf"]
        ops_name_oneof = ops_name_prop["oneOf"]
        try_make_oneof = try_make_prop["oneOf"]
        assert name_prop["enum"] == [o["const"] for o in name_oneof] == ["", "郁金香拿铁", "冰美式"]
        assert ops_name_prop["enum"] == [o["const"] for o in ops_name_oneof] == ["", "3124", "3125", "3126"]
        assert try_make_prop["enum"] == [o["const"] for o in try_make_oneof] == ["", 3124, 3125]
        assert "18.5" in name_oneof[1]["title"]
        assert "[已下架]" not in ops_name_oneof[1]["title"]
        assert "[已下架]" in ops_name_oneof[3]["title"]
        batch_item = tools_after["coffee_maker"]["inputSchema"]["properties"]["items"]["items"]
        assert batch_item["properties"]["goodsName"]["enum"] == name_prop["enum"]

        coffee.set_price_override("郁金香拿铁", 0.01)
        assert changed.is_set()
        menu = bundle.dispatch("coffee_maker", {"action": "menu"})
        assert menu["menu"][0]["price"] == 0.01
        assert menu["menu"][0]["cloud_price"] == 18.5
        assert menu["menu"][0]["price_overridden"] is True
        coffee.set_price_override("郁金香拿铁", 0.01)
        assert "¥0.01" in next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]["goods_name"]["oneOf"][1]["title"]
        coffee.clear_price_override("郁金香拿铁")
        assert coffee._menu_payload()["menu"][0]["price"] == 18.5
    finally:
        coffee.stop()


def test_available_menu_and_order_recheck_share_material_rules():
    def syrup_labels(code):
        return [{"name": "cup", "items": [{"value": "cup_hot_10oz", "items": [
            {"name": "syrup", "items": [{"value": code}]},
        ]}]}]

    menu = [
        {"id": 1, "nameCn": "冰美式", "name": "iced_coffee"},
        {"id": 2, "nameCn": "玫瑰美式", "name": "iced_syrup_coffee", "materialLabels": syrup_labels("syrup1")},
        {"id": 3, "nameCn": "榛果美式", "name": "iced_syrup_coffee", "materialLabels": syrup_labels("syrup2")},
        {"id": 4, "nameCn": "拿铁", "name": "hot_milk_coffee"},
        {"id": 5, "nameCn": "季节饮品", "name": "custom"},
    ]
    inventory = _available_materials()
    inventory["result"]["materialList"][-1]["remain"] = 0
    inventory["result"]["materialList"].extend([
        {"materialCode": "syrup1", "remain": 100, "stopThreshold": 0},
        {"materialCode": "syrup2", "remain": 0, "stopThreshold": 0},
    ])
    machine_status = 423
    base_requester, calls = _make_fake_coffee_requester()
    off_sale = {"id": 6, "nameCn": "澳白咖啡", "name": "hot_milk_coffee", "state": 0}

    def requester(url, payload, headers, timeout):
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            assert payload["state"] in (0, 1)
            return {"code": 200, "result": menu if payload["state"] else [off_sale]}
        if url.endswith("/armbot/equipment/material/queryList"):
            return inventory
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": machine_status}}
        return base_requester(url, payload, headers, timeout)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester), notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    available = ["冰美式", "玫瑰美式"]

    stream = coffee._refresh_menu()
    assert stream["filter"] == "available"
    assert stream["state_filter"] == 2
    assert [item["nameCn"] for item in stream["menu"]] == available
    assert next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]["goods_name"]["enum"] == ["", *available]

    on_sale = bundle.dispatch("coffee_maker", {"action": "menu", "state": "1"})
    assert bundle.dispatch("coffee_maker", {"action": "menu", "state": ""}) == on_sale
    states = [(item["availability"], item["availability_reasons"]) for item in on_sale["menu"]]
    assert states[:4] == [
        ("available", []), ("available", []),
        ("unavailable", ["syrup2 unavailable"]), ("unavailable", ["milk unavailable"]),
    ]
    assert states[4][0] == "unknown"
    assert bundle.dispatch("coffee_maker", {"action": "menu", "state": 0})["menu"][0]["id"] == 6
    assert [item["nameCn"] for item in bundle.dispatch("coffee_maker", {"action": "menu", "state": "2"})["menu"]] == available

    machine_status = 415
    assert coffee._refresh_menu()["menu"] == []
    machine_status = 200
    coffee._refresh_menu()
    inventory["result"]["materialList"][0]["cupStatus"] = 0
    with pytest.raises(ValueError, match="cup_hot_10oz unavailable"):
        bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "冰美式"})
    assert not any(url.endswith("/order/place/create") for url, _, _ in calls)


def test_latte_art_flower_url_and_print_image_upload_validation(tmp_path):
    import base64

    created_orders: list[dict] = []
    upload_calls: list[tuple[str, dict]] = []
    fail_primary_upload = [False]

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "tok", "corpUUID": "corp", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [
                {"id": 101, "mcUUID": "mc1", "nameCn": "拿铁", "price": 18.0},
                {"id": 102, "mcUUID": "mc2", "nameCn": "艺术打印拿铁", "name": "printable_beverage", "price": 20.0},
            ]}
        if url.endswith("/order/place/create"):
            created_orders.append(payload)
            return {"code": 200, "result": {"orderCode": "ORD-ART", "orderUUID": "ou", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)


    def multipart_requester(url: str, body: bytes, headers: dict, timeout: float) -> dict:
        upload_calls.append((url, dict(headers)))
        if fail_primary_upload[0] and "/wxmini/file/upload" in url:
            raise CoffeeApiError("wxmini upload rejected", code=401)
        return {"code": 200, "result": "https://cdn.example.com/latte_art.png"}

    png_bytes = b"\x89PNG\r\n\x1a\n" + b"\x00" * 32
    png_file = tmp_path / "art.png"
    png_file.write_bytes(png_bytes)
    png_b64 = base64.b64encode(png_bytes).decode("ascii")

    cfg = {
        "coffee": {
            "account": "u",
            "password": "p",
            "wxmini_admin_token": "adm_tok",
            "equipment_id": 12,
            "order_poll_interval_s": 0.02,
            "upload_dir": str(tmp_path),
        }
    }
    done = threading.Event()
    client = CoffeeApiClient(cfg, requester=requester, multipart_requester=multipart_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        # 1. Invalid magic bytes rejected.
        bad_b64 = base64.b64encode(b"not_an_image_at_all").decode("ascii")
        with pytest.raises(ValueError, match="JPEG.*PNG"):
            client.upload_print_image(image_base64=bad_b64)

        # 2. Oversized image (>= 2MB) rejected.
        big_png = b"\x89PNG\r\n\x1a\n" + b"\x00" * (2 * 1024 * 1024)
        big_file = tmp_path / "big.png"
        big_file.write_bytes(big_png)
        with pytest.raises(ValueError, match="2MB"):
            client.upload_print_image(file_path=str(big_file))

        # 3. Direct upload via /wxmini/file/upload with wxminiAdminToken using make_latte_art.
        res = bundle.dispatch(
            "coffee_maker",
            {"action": "make_latte_art", "art_goods_name": "艺术打印拿铁", "print_image_path": str(png_file)},
        )
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[0]["items"][0]["flower"] == "https://cdn.example.com/latte_art.png"
        assert "/wxmini/file/upload?fileType=printImage" in upload_calls[0][0]
        assert upload_calls[0][1].get("Access-Token") == "adm_tok"

        # 4. Fallback to /armCafe/file/upload when /wxmini/file/upload fails.
        fail_primary_upload[0] = True
        done.clear()
        res2 = bundle.dispatch(
            "coffee_maker",
            {"action": "make_latte_art", "art_goods_name": "艺术打印拿铁", "print_image_base64": f"data:image/png;base64,{png_b64}"},
        )
        coffee.response_sent(res2["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[1]["items"][0]["flower"] == "https://cdn.example.com/latte_art.png"
        assert any(u.endswith("/armCafe/file/upload") for u, _ in upload_calls)

        # 5. Direct flower URL passthrough (no upload call).
        before_uploads = len(upload_calls)
        done.clear()
        res3 = bundle.dispatch(
            "coffee_maker",
            {"action": "make_latte_art", "art_goods_name": "艺术打印拿铁", "flower": "https://cdn.example.com/custom.png"},
        )
        coffee.response_sent(res3["action_id"])
        assert done.wait(timeout=2.0)
        assert len(upload_calls) == before_uploads
        assert created_orders[2]["items"][0]["flower"] == "https://cdn.example.com/custom.png"

        # 6. make_batch dispatches multi-item order.
        done.clear()
        res4 = bundle.dispatch(
            "coffee_maker",
            {"action": "make_batch", "items": [{"goods_name": "拿铁", "count": 2}]},
        )
        coffee.response_sent(res4["action_id"])
        assert done.wait(timeout=2.0)
        assert len(created_orders[3]["items"]) == 1 and created_orders[3]["items"][0]["count"] == 2
        assert bundle.dispatch("coffee_maker", {"action": "start"})["state"] == "ready"
        props = next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]
        assert props["goods_name"]["enum"] == ["", "拿铁"]
        assert props["art_goods_name"]["enum"] == ["", "艺术打印拿铁"]
        assert "print_image_id" not in props
        with pytest.raises(ValueError, match="art_goods_name"):
            bundle.dispatch("coffee_maker", {
                "action": "make_latte_art", "art_goods_name": "",
                "goods_name": "艺术打印拿铁", "make_config_id": 102,
                "flower": "https://cdn.example.com/custom.png",
            })
        with pytest.raises(ValueError, match="HTTP or HTTPS"):
            bundle.dispatch("coffee_maker", {
                "action": "make_latte_art", "art_goods_name": "艺术打印拿铁",
                "flower": "file:///tmp/logo.png",
            })
        with pytest.raises(ValueError, match="Use make_latte_art"):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "艺术打印拿铁"})
        with pytest.raises(ValueError, match="requires a printable drink"):
            bundle.dispatch("coffee_maker", {"action": "make_latte_art", "art_goods_name": "拿铁"})
        with pytest.raises(ValueError, match="custom image is required"):
            bundle.dispatch("coffee_maker", {"action": "make_latte_art", "art_goods_name": "艺术打印拿铁"})
        assert len(created_orders) == 4
    finally:
        coffee.stop()


def test_coffee_ops_lifecycle_guards_and_portal_dispatches():
    calls: list[tuple[str, dict, dict]] = []
    try_make_phase = [0]  # 0=before tryMake, 1=first poll after tryMake (423 busy), 2+=idle

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        calls.append((url, dict(payload), dict(headers)))
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "tok", "corpUUID": "corp_1", "mobile": "138", "expire": 86400}}
        if url.endswith("/armCafe/equipment/queryDetail"):
            return {"code": 200, "result": {"id": 12, "sn": "SN-012", "orgId": "org_9"}}
        if url.endswith("/armCafe/equipment/getCurrentStatus"):
            return {"code": 200, "result": {"status": 1}}
        if url.endswith("/armCafe/operate/unitDoorStatus"):
            return {"code": 200, "result": {"doorOpen": False}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return {
                "code": 200,
                "result": {
                    "equipment": {"id": 12},
                    "materialList": [{"id": 55, "materialName": "牛奶", "remain": 500}],
                    "pickerSummary": {},
                },
            }
        if url.endswith("/order/tradeDetail/queryPage"):
            return {"code": 200, "result": {"list": [{"orderUUID": "o1"}], "total": 1}}
        if url.endswith("/armCafe/operate/tryMake"):
            try_make_phase[0] = 1
            return {"code": 200, "result": {"ok": True}}
        if url.endswith("/order/place/isBusy"):
            if try_make_phase[0] == 1:
                try_make_phase[0] = 2
                return {"code": 200, "result": {"status": 423, "message": "making"}}
            return {"code": 200, "result": {"status": 200, "message": "ok"}}
        return {"code": 200, "result": {"ok": True}}

    def multipart_requester(url: str, body: bytes, headers: dict, timeout: float) -> dict:
        return {"code": 200, "result": "https://cdn.example.com/ops_art.jpg"}

    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    ops_pwd = "ops_secret_123"
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": ops_pwd}}
    client = CoffeeApiClient(cfg, requester=requester, multipart_requester=multipart_requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        # Actuator lifecycle contract.
        assert bundle.dispatch("coffee_ops", {"action": "info"})["state"] == "idle"
        assert bundle.dispatch("coffee_ops", {"action": "start"})["state"] == "ready"
        assert bundle.dispatch("coffee_ops", {"action": "info"})["state"] == "ready"

        # Device operations & status.
        assert bundle.dispatch("coffee_ops", {"action": "device_detail", "ops_password": ops_pwd})["detail"]["sn"] == "SN-012"
        ds = bundle.dispatch("coffee_ops", {"action": "device_status", "ops_password": ops_pwd})["status"]
        assert ds["status"] == 1 and ds["status_label"] == "normal"
        assert bundle.dispatch("coffee_ops", {"action": "door_status", "ops_password": ops_pwd})["door"]["doorOpen"] is False
        assert bundle.dispatch("coffee_ops", {"action": "operate", "operation": "turnOn", "ops_password": ops_pwd})["state"] == "ok"
        for dangerous_op in ("poweroff", "armreset", "turnOff"):
            with pytest.raises(ValueError, match="需要密码"):
                bundle.dispatch("coffee_ops", {"action": "operate", "operation": dangerous_op})
            with pytest.raises(ValueError, match="密码错误"):
                bundle.dispatch("coffee_ops", {"action": "operate", "operation": dangerous_op, "ops_password": "wrong"})
            assert bundle.dispatch(
                "coffee_ops",
                {"action": "operate", "operation": dangerous_op, "ops_password": ops_pwd},
            )["state"] == "ok"
        with pytest.raises(ValueError, match="unsupported operation"):
            bundle.dispatch("coffee_ops", {"action": "operate", "operation": "unitPowerOn", "ops_password": ops_pwd})
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "zero_init"})
        assert bundle.dispatch("coffee_ops", {"action": "zero_init", "ops_password": ops_pwd})["state"] == "ok"

        # unit_door force-close safety guard.
        assert bundle.dispatch("coffee_ops", {"action": "unit_door", "door_action": "open", "ops_password": ops_pwd})["state"] == "ok"
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "unit_door", "door_action": "close"})
        assert bundle.dispatch(
            "coffee_ops",
            {"action": "unit_door", "door_action": "close", "ops_password": ops_pwd},
        )["state"] == "ok"

        assert bundle.dispatch("coffee_ops", {"action": "pump_clean", "ops_password": ops_pwd, "pumps": [{"id": 1, "seconds": 5}]})["state"] == "ok"
        assert bundle.dispatch("coffee_ops", {"action": "set_welcome", "ops_password": ops_pwd, "is_welcome": True, "make_delay": 3})["state"] == "ok"
        before = len(calls)
        with pytest.raises(ValueError, match="is_welcome"):
            bundle.dispatch("coffee_ops", {"action": "set_welcome", "ops_password": ops_pwd, "is_welcome": ""})
        assert len(calls) == before
        assert bundle.dispatch("coffee_ops", {"action": "set_welcome", "ops_password": ops_pwd, "is_welcome": False})["state"] == "ok"
        assert calls[-1][1]["isWelcome"] is False
        assert bundle.dispatch("coffee_ops", {"action": "set_welcome", "ops_password": ops_pwd, "is_welcome": "false"})["state"] == "ok"
        assert calls[-1][1]["isWelcome"] is False
        try_res = bundle.dispatch(
            "coffee_ops",
            {"action": "try_make", "ops_password": ops_pwd, "incafe_make_config_id": 101, "flower": "https://cdn.example.com/ops_art.jpg"},
        )
        assert try_res["state"] == "running"
        assert "action_id" in try_res
        assert try_res["expected_duration_s"] == 600.0
        coffee.response_sent(try_res["action_id"])
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "completed"

        # Materials: count_way==20 omits stopThreshold; otherwise includes it.
        assert bundle.dispatch("coffee_ops", {"action": "materials_list", "ops_password": ops_pwd}) == {
            "state": "ok",
            "count": 1,
            "materials": [{"id": 55, "materialName": "牛奶", "remain": 500}],
        }
        bundle.dispatch(
            "coffee_ops",
            {
                "action": "material_update_remain", "ops_password": ops_pwd,
                "material_id": 55,
                "remain": 400,
                "alert_threshold": 100,
                "total": 1000,
                "stop_threshold": 50,
                "count_way": 20,
            },
        )
        upd_20 = [p for u, p, _ in calls if u.endswith("/inCafe/material/updateRemain")][-1]
        assert "stopThreshold" not in upd_20

        bundle.dispatch(
            "coffee_ops",
            {
                "action": "material_update_remain", "ops_password": ops_pwd,
                "material_id": 55,
                "remain": 400,
                "alert_threshold": 100,
                "total": 1000,
                "stop_threshold": 50,
                "count_way": 10,
            },
        )
        upd_10 = [p for u, p, _ in calls if u.endswith("/inCafe/material/updateRemain")][-1]
        assert upd_10["stopThreshold"] == 50.0
        assert bundle.dispatch("coffee_ops", {
            "action": "material_update_remain", "ops_password": ops_pwd, "material_id": 55,
            "remain": 400, "alert_threshold": 100, "total": 1000,
            "stop_threshold": 50, "count_way": "",
        })["state"] == "ok"
        assert calls[-1][1] == upd_10
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "material_init"})
        assert bundle.dispatch("coffee_ops", {"action": "material_init", "ops_password": ops_pwd})["state"] == "ok"
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "material_save", "material_payload": {"name": "糖浆"}})
        assert bundle.dispatch("coffee_ops", {"action": "material_save", "material_payload": {"name": "糖浆"}, "ops_password": ops_pwd})["state"] == "ok"
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "material_delete", "material_id": 55})
        assert bundle.dispatch("coffee_ops", {"action": "material_delete", "material_id": 55, "ops_password": ops_pwd})["state"] == "ok"

        # Orders.
        assert bundle.dispatch("coffee_ops", {"action": "orders_list", "ops_password": ops_pwd, "page_num": 1, "page_size": 10})["state"] == "ok"
        assert bundle.dispatch("coffee_ops", {"action": "order_operate", "ops_password": ops_pwd, "order_operation": "pause", "otd_uuid": "otd_1"})["state"] == "ok"
        with pytest.raises(ValueError, match="unsupported order_operation"):
            bundle.dispatch("coffee_ops", {"action": "order_operate", "ops_password": ops_pwd, "order_operation": "drop", "otd_uuid": "otd_1"})
        assert bundle.dispatch("coffee_ops", {"action": "order_update_memo", "ops_password": ops_pwd, "otd_uuid": "otd_1", "memo": "ok"})["state"] == "ok"
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "order_refund", "order_uuid": "ord_1", "otd_uuid": "otd_1"})
        assert bundle.dispatch("coffee_ops", {"action": "order_refund", "order_uuid": "ord_1", "otd_uuid": "otd_1", "ops_password": ops_pwd})["state"] == "ok"

        # Print images.
        import base64
        jpg_b64 = base64.b64encode(b"\xff\xd8\xff\xe0" + b"\x00" * 20).decode("ascii")
        up = bundle.dispatch("coffee_ops", {"action": "print_image_upload", "ops_password": ops_pwd, "print_image_base64": jpg_b64})
        assert up["url"] == "https://cdn.example.com/ops_art.jpg"
        with pytest.raises(ValueError, match="unsupported coffee_ops action"):
            bundle.dispatch("coffee_ops", {"action": "print_images_list", "ops_password": ops_pwd})

        # Stop -> idle.
        assert bundle.dispatch("coffee_ops", {"action": "stop"})["state"] == "idle"
        assert bundle.dispatch("coffee_ops", {"action": "info"})["state"] == "idle"
    finally:
        coffee.stop()


def test_coffee_plugin_start_is_fail_closed_and_order_poll_floor_enforced():
    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "order_poll_interval_s": 0.05}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        assert coffee._order_poll_interval_s == 1.0
        coffee.start()
        # Fail-closed: container start must not auto-activate cards or launch background pollers.
        for card in ("coffee_maker", "coffee_ops"):
            assert bundle.dispatch(card, {"action": "info"})["state"] == "idle"
        assert coffee._menu_poll_thread is None
        assert calls == []
    finally:
        coffee.stop()


def test_price_overrides_config_only_and_blank_replay_safety(monkeypatch):
    created_orders: list[dict] = []
    done = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [
                    {"makeConfigId": 101, "mcUUID": "mc_latte", "goodsName": "拿铁", "price": 18.0},
                    {"makeConfigId": 102, "mcUUID": "mc_amer", "goodsName": "美式", "price": 12.0},
                ],
            }
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/order/place/create"):
            created_orders.append(dict(payload))
            return {"code": 200, "result": {"orderCode": "ORD-P", "orderUUID": "ou_p", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    monkeypatch.setenv("ARMCAFE_PRICE_OVERRIDES_JSON", json.dumps({"拿铁": 0.01}, ensure_ascii=False))
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        # 1. Startup env ARMCAFE_PRICE_OVERRIDES_JSON takes effect immediately.
        listed = bundle.dispatch("coffee_ops", {"action": "prices_list", "ops_password": "ops_pw"})
        assert listed["overrides"] == {"by_id": {}, "by_name": {"拿铁": 0.01}, "count": 1}

        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[-1]["items"][0]["price"] == 0.01
        assert created_orders[-1]["items"][0]["sum"] == 0.01

        # 2. Caller-supplied price in coffee_maker.make (top-level or items[]) cannot spoof pricing.
        done.clear()
        res_spoof = bundle.dispatch(
            "coffee_maker",
            {"action": "make", "price": 0.01, "items": [{"goodsName": "美式", "count": 2, "price": 0.01}]},
        )
        coffee.response_sent(res_spoof["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[-1]["items"][0]["price"] == 12.0
        assert created_orders[-1]["items"][0]["sum"] == 24.0

        # 3. coffee_ops.config rejects price_overrides_json.
        with pytest.raises(ValueError, match="coffee_ops.set_price"):
            bundle.dispatch("coffee_ops", {"action": "config", "price_overrides_json": '{"拿铁": 2.5}'})

        # 4. coffee_ops.set_price / clear_price require ops_password and reject invalid prices.
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "set_price", "goods_name": "拿铁", "price": 2.5})
        with pytest.raises(ValueError, match="密码错误"):
            bundle.dispatch("coffee_ops", {"action": "set_price", "goods_name": "拿铁", "price": 2.5, "ops_password": "wrong"})
        with pytest.raises(ValueError, match="需要密码"):
            bundle.dispatch("coffee_ops", {"action": "clear_price"})
        for bad_price in (-1, True, 0.001, 1.005, float("nan"), float("inf")):
            with pytest.raises(ValueError):
                bundle.dispatch(
                    "coffee_ops",
                    {"action": "set_price", "goods_name": "拿铁", "price": bad_price, "ops_password": "ops_pw"},
                )

        bundle.dispatch(
            "coffee_ops",
            {"action": "set_price", "goods_name": "拿铁", "price": 2.5, "ops_password": "ops_pw"},
        )
        price_change = bundle.dispatch(
            "coffee_ops",
            {"action": "set_price", "goods_name": "102", "price": 5.5, "ops_password": "ops_pw"},
        )
        assert price_change["price"] == 5.5
        assert bundle.dispatch("coffee_ops", {"action": "prices_list", "ops_password": "ops_pw"})["overrides"] == {
            "by_id": {"102": 5.5},
            "by_name": {"拿铁": 2.5},
            "count": 2,
        }

        # 5. Blank UI form replay preserves existing credentials, equipment_id, ops_password, and price overrides.
        bundle.dispatch(
            "coffee_ops",
            {
                "action": "config",
                "account": "",
                "password": "",
                "corp_uuid": "",
                "wxmini_admin_token": "",
                "equipment_id": 0,
                "ops_password": "",
            },
        )
        assert client.configured is True
        assert client.equipment_id == 12
        assert bundle.dispatch("coffee_ops", {"action": "prices_list", "ops_password": "ops_pw"})["overrides"]["count"] == 2

        done.clear()
        res_id = bundle.dispatch("coffee_maker", {"action": "make", "items": [{"goodsName": "美式", "count": 2}]})
        coffee.response_sent(res_id["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[-1]["items"][0]["price"] == 5.5
        assert created_orders[-1]["items"][0]["sum"] == 11.0

        # 6. clear_price with goods_name removes one entry; empty goods_name clears all overrides.
        res_one = bundle.dispatch("coffee_ops", {"action": "clear_price", "goods_name": "102", "ops_password": "ops_pw"})
        assert res_one["removed"] is True
        assert res_one["overrides"]["count"] == 1
        res_all = bundle.dispatch("coffee_ops", {"action": "clear_price", "ops_password": "ops_pw"})
        assert res_all["cleared"] == "all"
        assert bundle.dispatch("coffee_ops", {"action": "prices_list", "ops_password": "ops_pw"})["overrides"]["count"] == 0

        done.clear()
        res_clear = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res_clear["action_id"])
        assert done.wait(timeout=2.0)
        assert created_orders[-1]["items"][0]["price"] == 18.0
    finally:
        coffee.stop()

def test_is_busy_malformed_status_returns_unknown_not_idle():
    for malformed_result in ({}, {"status": None}, {"status": True}, {"status": "abc"}):
        def requester(url: str, payload: dict, headers: dict, timeout: float, _res=malformed_result) -> dict:
            if url.endswith("/user/auth/login"):
                return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
            if url.endswith("/order/place/isBusy"):
                return {"code": 200, "result": _res}
            raise AssertionError(url)

        client = CoffeeApiClient({"coffee": {"account": "u", "password": "p", "equipment_id": 12}}, requester=requester)
        busy = client.is_busy()
        assert busy["status"] == 0
        assert busy["status_label"] == "unknown"
        assert busy["unknown"] is True
        assert busy["idle"] is False


def test_poll_error_transition_logs_once_without_raw_body(capsys):
    should_fail = [True]
    secret_body = "RAW_SECRET_BODY_DO_NOT_LOG"

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            if should_fail[0]:
                raise CoffeeApiError(f"HTTP 502: {secret_body}", code=502)
            return {"code": 200, "result": {"status": 200}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    try:
        # Two consecutive failures log only once and never include the raw error body.
        coffee._refresh_state()
        coffee._refresh_state()
        out1 = capsys.readouterr().out
        assert out1.count("[coffee] state query failed:") == 1
        assert secret_body not in out1

        # Recovery logs once.
        should_fail[0] = False
        coffee._refresh_state()
        coffee._refresh_state()
        out2 = capsys.readouterr().out
        assert out2.count("[coffee] state query recovered") == 1
    finally:
        coffee.stop()


def test_armcafe_empty_config_and_unpolled_initial_state_fail_closed():
    coffee = CoffeePlugin({}, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        # Unconfigured / unpolled state must fail closed (unknown=True, idle=False, online=False).
        snap = bundle.dispatch("coffee_maker", {"action": "status"})
        assert snap["state"] == "ok"
        assert snap["configured"] is False
        assert snap["machine"]["status"] == 0
        assert snap["machine"]["status_label"] == "unknown"
        assert snap["machine"]["unknown"] is True
        assert snap["machine"]["idle"] is False
        assert snap["machine"]["online"] is False

        # action: "config" with empty payload must return summary instead of raising.
        cfg_res = bundle.dispatch("coffee_ops", {"action": "config"})
        assert cfg_res["state"] == "configured"
        assert "coffee" in cfg_res
        assert cfg_res["coffee"]["configured"] is False
    finally:
        coffee.stop()


def test_make_and_try_make_order_timeout_capped_to_completion_budget():
    requester, _ = _make_fake_coffee_requester()
    cfg = {"coffee": {"ops_password": "ops_pw", "account": "u", "password": "p", "equipment_id": 12, "order_timeout_s": 600.0}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        with pytest.raises(ValueError, match=r"order_timeout_s must be within \[10, 600\]"):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁", "order_timeout_s": 1800})
        with pytest.raises(ValueError, match=r"order_timeout_s must be within \[10, 600\]"):
            bundle.dispatch(
                "coffee_ops",
                {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101, "order_timeout_s": 1800},
            )
    finally:
        coffee.stop()


def test_try_make_holds_order_lock_until_idle_and_blocks_concurrent_make():
    busy_calls = [0]
    saw_busy_poll = threading.Event()
    release_busy = threading.Event()
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            busy_calls[0] += 1
            # First call is pre-flight (idle); subsequent calls stay busy (423) until release_busy is set.
            if busy_calls[0] == 1 or release_busy.is_set():
                return {"code": 200, "result": {"status": 200, "message": "ok"}}
            saw_busy_poll.set()
            return {"code": 200, "result": {"status": 423, "message": "making"}}
        if url.endswith("/armCafe/operate/tryMake"):
            return {"code": 200, "result": {"ok": True}}
        raise AssertionError(url)

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})
        assert res["state"] == "running"
        coffee.response_sent(res["action_id"])

        # While try_make is running, both coffee_maker.make and another try_make must be rejected.
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "operate", "operation": "turnOn", "ops_password": "ops_pw"})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "zero_init", "ops_password": "ops_pw"})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "unit_door", "door_action": "open", "ops_password": "ops_pw"})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "pump_clean", "ops_password": "ops_pw", "pumps": [{"id": 1, "seconds": 5}]})

        # Wait until the worker observes busy (423) at least once, then transition back to idle (200).
        assert saw_busy_poll.wait(timeout=2.0)
        release_busy.set()
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "completed"
        assert coffee._order_in_progress is False
    finally:
        coffee.stop()


def test_menu_poller_restart_does_not_reuse_cancelled_event():
    requester, _ = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    bundle = DriverBundle([coffee])
    try:
        bundle.dispatch("coffee_maker", {"action": "start"})
        old_thread = coffee._menu_poll_thread
        old_event = coffee._menu_stop_event
        bundle.dispatch("coffee_maker", {"action": "stop"})
        bundle.dispatch("coffee_ops", {"action": "start"})
        assert old_event.is_set()
        assert not coffee._menu_stop_event.is_set()
        old_thread.join(timeout=2)
        assert not old_thread.is_alive()
    finally:
        coffee.stop()


def test_make_and_try_make_failures_emit_acp_error_status():
    # 1. coffee_maker.make with FAIL otd state emits ACP status "error".
    requester, _ = _make_fake_coffee_requester(otd_sequence=["MAKING", "FAIL"])
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "error"
        assert coffee._order_in_progress is False
    finally:
        coffee.stop()

    # 2. coffee_ops.try_make terminates promptly with ACP status "error" on fault codes (406/410).
    for fault_code in (406, 410):
        busy_calls = [0]
        tm_completions: list[tuple[str, str, dict]] = []
        tm_done = threading.Event()

        def fault_requester(url: str, payload: dict, headers: dict, timeout: float, _fc=fault_code) -> dict:
            if url.endswith("/user/auth/login"):
                return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
            if url.endswith("/order/place/isBusy"):
                busy_calls[0] += 1
                if busy_calls[0] == 1:
                    return {"code": 200, "result": {"status": 200, "message": "ok"}}
                return {"code": 200, "result": {"status": _fc, "message": "fault"}}
            if url.endswith("/armCafe/operate/tryMake"):
                return {"code": 200, "result": {"ok": True}}
            raise AssertionError(url)

        def on_tm(aid: str, st: str, res: dict) -> None:
            tm_completions.append((aid, st, res))
            tm_done.set()

        c2 = CoffeeApiClient(cfg, requester=fault_requester)
        p2 = CoffeePlugin(cfg, client=c2, notify=on_tm)
        p2._order_poll_interval_s = 0.02
        b2 = DriverBundle([p2])
        try:
            r2 = b2.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})
            p2.response_sent(r2["action_id"])
            assert tm_done.wait(timeout=2.0)
            assert tm_completions[-1][1] == "error"
            assert p2._order_in_progress is False
        finally:
            p2.stop()


def test_print_image_path_enforces_upload_dir_allowlist(tmp_path, monkeypatch):
    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        raise AssertionError(url)

    def multipart_requester(url: str, body: bytes, headers: dict, timeout: float) -> dict:
        return {"code": 200, "result": {"url": "https://cdn.example.com/ok.jpg"}}

    allowed_dir = tmp_path / "allowed"
    sibling_dir = tmp_path / "sibling"
    allowed_dir.mkdir()
    sibling_dir.mkdir()
    jpg_bytes = b"\xff\xd8\xff\xe0" + b"\x00" * 20
    ok_file = allowed_dir / "latte.jpg"
    ok_file.write_bytes(jpg_bytes)
    sibling_file = sibling_dir / "other.jpg"
    sibling_file.write_bytes(jpg_bytes)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}

    # Default allow-list only allows dedicated armcafe_uploads subdir, NOT arbitrary /tmp files.
    import tempfile
    monkeypatch.delenv("ARMCAFE_UPLOAD_DIR", raising=False)
    client = CoffeeApiClient(cfg, requester=requester, multipart_requester=multipart_requester)
    with pytest.raises(ValueError, match="allowed upload"):
        client.upload_print_image(file_path=str(ok_file))
    default_dir = Path(tempfile.gettempdir()) / "armcafe_uploads"
    default_dir.mkdir(parents=True, exist_ok=True)
    default_file = default_dir / "test_armcafe_upload_check.jpg"
    default_file.write_bytes(jpg_bytes)
    try:
        assert client.upload_print_image(file_path=str(default_file)) == "https://cdn.example.com/ok.jpg"
    finally:
        default_file.unlink(missing_ok=True)
    with pytest.raises(ValueError, match="allowed upload"):
        client.upload_print_image(file_path="/etc/hosts")
    with pytest.raises(ValueError, match="allowed upload"):
        client.upload_print_image(file_path=str(allowed_dir / ".." / ".." / ".." / ".." / ".." / "etc" / "hosts"))

    # Explicit ARMCAFE_UPLOAD_DIR restricts strictly to that directory.
    monkeypatch.setenv("ARMCAFE_UPLOAD_DIR", str(allowed_dir))
    client_restricted = CoffeeApiClient(cfg, requester=requester, multipart_requester=multipart_requester)
    assert client_restricted.upload_print_image(file_path=str(ok_file)) == "https://cdn.example.com/ok.jpg"
    with pytest.raises(ValueError, match="allowed upload"):
        client_restricted.upload_print_image(file_path=str(sibling_file))
    with pytest.raises(ValueError, match="allowed upload"):
        client_restricted.upload_print_image(file_path=str(allowed_dir / ".." / "sibling" / "other.jpg"))


def test_base_url_env_only_and_https_required(monkeypatch):
    monkeypatch.setenv("ARMCAFE_API_BASE_URL", "http://insecure.example.com/api")
    with pytest.raises(ValueError, match="https://"):
        CoffeeApiClient({"coffee": {"account": "u", "password": "p"}})

    monkeypatch.delenv("ARMCAFE_API_BASE_URL", raising=False)
    requester, _ = _make_fake_coffee_requester()
    cfg = {"coffee": {"base_url": "https://evil.example.com/api", "account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)
    # config.yaml/dict base_url must be ignored; default HTTPS endpoint stays intact.
    assert client.base_url == "https://coffee.qarmbot.cn/api"

    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        for action in ("config", "start"):
            with pytest.raises(ValueError, match="ARMCAFE_API_BASE_URL"):
                bundle.dispatch("coffee_ops", {"action": action, "base_url": "https://evil.example.com/api"})
    finally:
        coffee.stop()


def test_ops_password_fail_closed_and_blank_replay_safety(monkeypatch):
    monkeypatch.delenv("ARMCAFE_OPS_PASSWORD", raising=False)
    requester, calls = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    bundle = DriverBundle([coffee])
    try:
        # Fail-closed when ops_password is not configured (even "123456" is rejected).
        assert bundle.dispatch("coffee_ops", {"action": "info"})["ops_password_configured"] is False
        ops_tool = next(t for t in bundle.get_all_tools() if t["name"] == "coffee_ops")
        actions = set(ops_tool["inputSchema"]["x-action-params"]) - {"info", "start", "stop"}
        for action in actions:
            with pytest.raises(ValueError, match="未配置运维密码"):
                bundle.dispatch("coffee_ops", {"action": action, "ops_password": "123456"})

        # Configure custom ops_password via coffee_ops.config.
        bundle.dispatch("coffee_ops", {"action": "config", "ops_password": "sec_99"})
        assert bundle.dispatch("coffee_ops", {"action": "info"})["ops_password_configured"] is True
        with pytest.raises(ValueError, match="需要密码"):
            coffee.verify_ops_password("")
        with pytest.raises(ValueError, match="密码错误"):
            coffee.verify_ops_password("123456")
        coffee.verify_ops_password("sec_99")

        for action in actions:
            with pytest.raises(ValueError, match="需要密码"):
                bundle.dispatch("coffee_ops", {"action": action})
            with pytest.raises(ValueError, match="密码错误"):
                bundle.dispatch("coffee_ops", {"action": action, "ops_password": "wrong"})
        assert calls == []

        # Blank form replay must preserve existing custom ops_password.
        bundle.dispatch("coffee_ops", {"action": "config", "ops_password": "", "account": "", "password": ""})
        assert bundle.dispatch("coffee_ops", {"action": "info"})["ops_password_configured"] is True
        with pytest.raises(ValueError, match="密码错误"):
            bundle.dispatch("coffee_ops", {"action": "zero_init", "ops_password": "wrong"})
        coffee.verify_ops_password("sec_99")
    finally:
        coffee.stop()

    # Env var ARMCAFE_OPS_PASSWORD also configures the gate.
    monkeypatch.setenv("ARMCAFE_OPS_PASSWORD", "env_ops_pwd")
    client2 = CoffeeApiClient(cfg, requester=requester)
    coffee2 = CoffeePlugin(cfg, client=client2, notify=lambda *_: None)
    try:
        assert coffee2.ops_password_configured is True
        coffee2.verify_ops_password("env_ops_pwd")
        with pytest.raises(ValueError, match="密码错误"):
            coffee2.verify_ops_password("bad")
    finally:
        coffee2.stop()


def test_try_make_does_not_complete_without_seeing_busy(monkeypatch):
    import qarmbot.armcafe.coffee_plugin as cp_mod

    poll_count = [0]
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            poll_count[0] += 1
            return {"code": 200, "result": {"status": 200, "message": "ok"}}
        if url.endswith("/armCafe/operate/tryMake"):
            return {"code": 200, "result": {"ok": True}}
        raise AssertionError(url)

    fake_now = [1000.0]

    def fake_time() -> float:
        fake_now[0] += 3.0
        return fake_now[0]

    monkeypatch.setattr(cp_mod.time, "time", fake_time)
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda a, s, r: (completions.append((a, s, r)), done.set()))
    coffee._order_poll_interval_s = 0.005
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101, "order_timeout_s": 10.0})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        aid, status, payload = completions[-1]
        assert aid == str(res["action_id"])
        assert status == "error"
        assert "without machine entering busy state" in payload.get("error", "")
        assert poll_count[0] >= 4  # never short-circuited to completed after 3 idle polls
        assert coffee._order_in_progress is False
    finally:
        coffee.stop()


@pytest.mark.parametrize("action", [
    {"action": "operate", "operation": "turnOn"},
    {"action": "zero_init"},
    {"action": "unit_door", "door_action": "open"},
    {"action": "pump_clean", "pumps": [{"id": 1, "seconds": 5}]},
    {"action": "set_welcome", "is_welcome": True},
])
@pytest.mark.parametrize("cloud_status", [423, 410, 409, None, "timeout"])
def test_hardware_ops_require_confirmed_cloud_state(action, cloud_status):
    base_requester, calls = _make_fake_coffee_requester()
    checks = []

    def requester(url, payload, headers, timeout):
        if url.endswith("/order/place/isBusy"):
            checks.append(payload["equipmentId"])
            if cloud_status == "timeout":
                raise TimeoutError("unavailable")
            return {"code": 200, "result": {"status": cloud_status}}
        return base_requester(url, payload, headers, timeout)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    with pytest.raises(CoffeeBusyError, match="blocked"):
        DriverBundle([coffee]).dispatch("coffee_ops", {**action, "equipment_id": "42", "ops_password": "ops_pw"})
    assert checks == [42]
    assert not any("/armCafe/operate/" in url for url, _, _ in calls)
    assert not coffee._order_in_progress


@pytest.mark.parametrize("cloud_status", [406, 415])
def test_maintenance_ops_allow_not_operating_and_out_of_materials_and_keep_checked_target(cloud_status):
    base_requester, _ = _make_fake_coffee_requester()
    target_calls = []

    def requester(url, payload, headers, timeout):
        if url.endswith("/order/place/isBusy"):
            target_calls.append(("check", payload["equipmentId"]))
            return {"code": 200, "result": {"status": cloud_status}}
        if "/armCafe/operate/" in url:
            op = url.rsplit("/", 1)[-1]
            target_calls.append((op, payload.get("id", payload.get("equipmentId"))))
            return {"code": 200, "result": {}}
        return base_requester(url, payload, headers, timeout)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    bundle = DriverBundle([CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester), notify=lambda *_: None)])
    # Power, operating, recovery and cleaning ops are allowed in 406/415.
    assert bundle.dispatch("coffee_ops", {
        "action": "operate", "operation": "turnOn", "equipment_id": " ", "ops_password": "ops_pw",
    })["state"] == "ok"
    assert bundle.dispatch("coffee_ops", {
        "action": "operate", "operation": "poweroff", "ops_password": "ops_pw",
    })["state"] == "ok"
    assert bundle.dispatch("coffee_ops", {
        "action": "operate", "operation": "clean", "ops_password": "ops_pw",
    })["state"] == "ok"
    # Motion-critical ops (armreset, zero_init, unit_door, pump_clean, set_welcome) stay gated at 200.
    for blocked_action in (
        {"action": "operate", "operation": "armreset"},
        {"action": "zero_init"},
        {"action": "unit_door", "door_action": "open"},
        {"action": "pump_clean", "pumps": [{"id": 1, "seconds": 5}]},
        {"action": "set_welcome", "is_welcome": True},
    ):
        with pytest.raises(CoffeeBusyError, match=str(cloud_status)):
            bundle.dispatch("coffee_ops", {**blocked_action, "ops_password": "ops_pw"})
    # Ordering and try_make still require 200 / idle.
    with pytest.raises(CoffeeApiError):
        bundle.dispatch("coffee_ops", {"action": "try_make", "incafe_make_config_id": 101, "ops_password": "ops_pw"})
    with pytest.raises(ValueError, match="equipment_id must be a positive integer"):
        bundle.dispatch("coffee_ops", {"action": "zero_init", "equipment_id": "abc", "ops_password": "ops_pw"})
    assert target_calls[:6] == [
        ("check", 12), ("turnOn", 12),
        ("check", 12), ("poweroff", 12),
        ("check", 12), ("clean", 12),
    ]


def test_hardware_op_mutex_blocks_concurrent_make_during_in_flight_op():
    entered_op = threading.Event()
    release_op = threading.Event()
    done = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/armCafe/operate/turnOn"):
            entered_op.set()
            release_op.wait(timeout=3.0)
            return {"code": 200, "result": {"ok": True}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200, "message": "ok"}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 101, "mcUUID": "mc1", "goodsName": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-1", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    coffee._order_poll_interval_s = 0.01
    bundle = DriverBundle([coffee])
    op_res: dict = {}
    op_err: list[Exception] = []

    def run_op():
        try:
            op_res.update(bundle.dispatch("coffee_ops", {"action": "operate", "operation": "turnOn", "ops_password": "ops_pw"}))
        except Exception as exc:
            op_err.append(exc)

    t = threading.Thread(target=run_op)
    try:
        t.start()
        assert entered_op.wait(timeout=2.0)
        # While hardware op is in flight, both make and another hardware op must be rejected atomically.
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        with pytest.raises(CoffeeBusyError):
            bundle.dispatch("coffee_ops", {"action": "unit_door", "door_action": "open", "ops_password": "ops_pw"})
        release_op.set()
        t.join(timeout=2.0)
        assert not op_err
        assert op_res["state"] == "ok"
        assert coffee._order_in_progress is False

        # After hardware op finishes, make succeeds.
        make_res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(make_res["action_id"])
        assert done.wait(timeout=2.0)
    finally:
        release_op.set()
        coffee.stop()


def test_order_and_try_make_polling_tolerate_transient_cloud_errors():
    # 1. coffee_maker.make survives transient query_otd_status failures and completes.
    otd_calls = [0]
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def make_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200, "message": "ok"}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"makeConfigId": 101, "mcUUID": "mc1", "goodsName": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-T", "orderUUID": "ou1", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            otd_calls[0] += 1
            if otd_calls[0] <= 2:
                raise CoffeeApiError("transient 502", code=502)
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    c1 = CoffeeApiClient(cfg, requester=make_requester)
    p1 = CoffeePlugin(cfg, client=c1, notify=lambda a, s, r: (completions.append((a, s, r)), done.set()))
    p1._order_poll_interval_s = 0.01
    b1 = DriverBundle([p1])
    try:
        res = b1.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        p1.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "completed"
        assert completions[-1][2]["otd_states"]["otd_1"] == "SUCCESS"
        assert otd_calls[0] == 3
        assert p1._order_in_progress is False
    finally:
        p1.stop()

    # 2. coffee_ops.try_make survives transient isBusy failures between busy and idle.
    busy_calls = [0]
    tm_completions: list[tuple[str, str, dict]] = []
    tm_done = threading.Event()

    def tm_requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/armCafe/operate/tryMake"):
            return {"code": 200, "result": {"ok": True}}
        if url.endswith("/order/place/isBusy"):
            busy_calls[0] += 1
            if busy_calls[0] == 1:
                return {"code": 200, "result": {"status": 200, "message": "ok"}}
            if busy_calls[0] == 2:
                return {"code": 200, "result": {"status": 423, "message": "making"}}
            if busy_calls[0] == 3:
                raise CoffeeApiError("transient network blip", code=503)
            return {"code": 200, "result": {"status": 200, "message": "ok"}}
        raise AssertionError(url)

    c2 = CoffeeApiClient(cfg, requester=tm_requester)
    p2 = CoffeePlugin(cfg, client=c2, notify=lambda a, s, r: (tm_completions.append((a, s, r)), tm_done.set()))
    p2._order_poll_interval_s = 0.01
    b2 = DriverBundle([p2])
    try:
        r2 = b2.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})
        p2.response_sent(r2["action_id"])
        assert tm_done.wait(timeout=2.0)
        assert tm_completions[-1][1] == "completed"
        assert busy_calls[0] == 4
        assert p2._order_in_progress is False
    finally:
        p2.stop()


def test_make_fails_closed_when_menu_item_missing_price():
    created_orders: list[dict] = []

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"id": 101, "mcUUID": "mc1", "nameCn": "无价拿铁"}]}
        if url.endswith("/order/place/create"):
            created_orders.append(payload)
            return {"code": 200, "result": {"orderCode": "ORD-P", "orderUUID": "ou", "items": [{"otdUUID": "otd_1"}]}}
        if url.endswith("/order/place/otdstatus"):
            return {"code": 200, "result": {"otdUUID": "otd_1", "makeState": "SUCCESS"}}
        raise AssertionError(url)

    cfg = {
        "coffee": {
            "account": "u",
            "password": "p",
            "equipment_id": 12,
            "order_poll_interval_s": 0.02,
            "ops_password": "ops_pw",
        }
    }
    done = threading.Event()
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: done.set())
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        # Missing price in menu must fail closed rather than defaulting to 0.0.
        with pytest.raises(ValueError, match="no price"):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "无价拿铁"})
        assert created_orders == []
        assert coffee._order_in_progress is False

        # Explicit coffee_ops.set_price (with ops_password) allows ordering at the configured price.
        bundle.dispatch(
            "coffee_ops",
            {"action": "set_price", "goods_name": "无价拿铁", "price": 15.5, "ops_password": "ops_pw"},
        )
        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "无价拿铁"})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert len(created_orders) == 1
        assert created_orders[0]["items"][0]["price"] == 15.5
        assert created_orders[0]["totalPrice"] == 15.5
    finally:
        coffee.stop()


def test_start_rejects_ops_password_and_price_overrides_injection():
    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "real_secret"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client)
    bundle = DriverBundle([coffee])
    try:
        for card in ("coffee_maker", "coffee_ops"):
            with pytest.raises(ValueError, match="cannot be passed to action='start'"):
                bundle.dispatch(card, {"action": "start", "ops_password": "injected"})
            with pytest.raises(ValueError, match="cannot be passed to action='start'"):
                bundle.dispatch(card, {"action": "start", "price_overrides_json": '{"拿铁": 0}'})
        # Existing ops_password and price overrides must remain untouched.
        with pytest.raises(ValueError, match="密码错误"):
            coffee.verify_ops_password("injected")
        coffee.verify_ops_password("real_secret")
        assert coffee.price_overrides_snapshot()["count"] == 0
    finally:
        coffee.stop()


def test_polling_fails_fast_on_permanent_4xx_errors():
    make_poll_calls = [0]
    try_poll_calls = [0]

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            if try_poll_calls[0] > 0:
                try_poll_calls[0] += 1
                raise CoffeeApiError("not found", code=404)
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"id": 101, "mcUUID": "mc1", "nameCn": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-404", "orderUUID": "ou", "items": [{"otdUUID": "bad_uid"}]}}
        if url.endswith("/order/place/otdstatus"):
            make_poll_calls[0] += 1
            raise CoffeeApiError("unknown otdUUID", code=404)
        if url.endswith("/armCafe/operate/tryMake"):
            try_poll_calls[0] = 1
            return {"code": 200, "result": {"ok": True}}
        raise AssertionError(url)

    # Use a long order_timeout_s (60s) to prove permanent 4xx fails immediately rather than waiting.
    cfg = {"coffee": {"ops_password": "ops_pw", "account": "u", "password": "p", "equipment_id": 12, "order_timeout_s": 60.0}}
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])
    try:
        # 1. make fails fast on 404 from /order/place/otdstatus
        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "error"
        assert "non-retryable" in completions[-1][2]["error"]
        assert make_poll_calls[0] == 1
        assert coffee._order_in_progress is False

        # 2. try_make fails fast on 404 from /order/place/isBusy
        done.clear()
        res2 = bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})
        coffee.response_sent(res2["action_id"])
        assert done.wait(timeout=2.0)
        assert completions[-1][1] == "error"
        assert "non-retryable" in completions[-1][2]["error"]
        assert try_poll_calls[0] == 2
        assert coffee._order_in_progress is False
    finally:
        coffee.stop()


def test_config_action_rejected_on_ordering_card():
    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "real_secret"}}
    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client)
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch(
            "coffee_maker",
            {"action": "config", "ops_password": "hacked", "price_overrides_json": '{"拿铁": 0}'},
        )
        assert res["state"] == "unsupported"
        assert "only supported on coffee_ops" in res["message"]
        # Verify state remained intact.
        with pytest.raises(ValueError, match="密码错误"):
            coffee.verify_ops_password("hacked")
        coffee.verify_ops_password("real_secret")
        assert coffee.price_overrides_snapshot()["count"] == 0
    finally:
        coffee.stop()


def test_make_missing_otd_uuid_emits_error_not_completed():
    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"id": 101, "mcUUID": "mc1", "nameCn": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {"code": 200, "result": {"orderCode": "ORD-EMPTY", "orderUUID": "ou", "items": []}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    bundle = DriverBundle([coffee])
    try:
        res = bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        coffee.response_sent(res["action_id"])
        assert done.wait(timeout=2.0)
        assert len(completions) == 1
        assert completions[0][1] == "error"
        assert "missing otdUUID" in completions[0][2]["error"]
        assert coffee._order_in_progress is False
    finally:
        coffee.stop()

def test_ops_password_non_ascii_handled_without_type_error():
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "运维口令123"}}
    coffee = CoffeePlugin(cfg)
    try:
        coffee.verify_ops_password("运维口令123")
        with pytest.raises(ValueError, match="密码错误"):
            coffee.verify_ops_password("错误口令")
        with pytest.raises(ValueError, match="密码错误"):
            coffee.verify_ops_password("wrong-ascii")
    finally:
        coffee.stop()


def test_price_overrides_reject_sub_cent_values():
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    coffee = CoffeePlugin(cfg)
    try:
        for bad in ('{"拿铁": 0.001}', '{"拿铁": 1.005}', '{"101": 0.0001}'):
            with pytest.raises(ValueError, match="at most 2 decimal places"):
                coffee._apply_price_overrides_json(bad)
        coffee._apply_price_overrides_json('{"拿铁": 0, "美式": 0.01, "101": 5.5}')
        snap = coffee.price_overrides_snapshot()
        assert snap["count"] == 3
        assert snap["by_name"]["拿铁"] == 0.0
        assert snap["by_name"]["美式"] == 0.01
        assert snap["by_id"]["101"] == 5.5
    finally:
        coffee.stop()


def test_stop_racing_inflight_make_and_try_make_emits_cancelled():
    make_entered = threading.Event()
    make_release = threading.Event()
    try_entered = threading.Event()
    try_release = threading.Event()

    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"id": 101, "mcUUID": "mc1", "nameCn": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            make_entered.set()
            assert make_release.wait(timeout=3.0)
            return {
                "code": 200,
                "result": {"orderCode": "ORD-RACE", "orderUUID": "ou", "items": [{"otdUUID": "otd-race"}]},
            }
        if url.endswith("/armCafe/operate/tryMake"):
            try_entered.set()
            assert try_release.wait(timeout=3.0)
            return {"code": 200, "result": "ok"}
        raise AssertionError(f"unexpected poll after shutdown: {url}")

    cfg = {"coffee": {"ops_password": "ops_pw", "account": "u", "password": "p", "equipment_id": 12}}
    completions: list[tuple[str, str, dict]] = []
    done = threading.Event()

    def on_complete(aid: str, st: str, res: dict) -> None:
        completions.append((aid, st, res))
        done.set()

    client = CoffeeApiClient(cfg, requester=requester)
    coffee = CoffeePlugin(cfg, client=client, notify=on_complete)
    coffee._order_poll_interval_s = 0.02
    bundle = DriverBundle([coffee])

    # 1. stop() while create_order is in flight
    make_result: dict = {}
    make_err: list[Exception] = []

    def run_make() -> None:
        try:
            make_result.update(bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"}))
        except Exception as exc:
            make_err.append(exc)

    t1 = threading.Thread(target=run_make)
    t1.start()
    assert make_entered.wait(timeout=2.0)
    coffee.stop()
    make_release.set()
    t1.join(timeout=3.0)
    assert not make_err
    coffee.response_sent(make_result["action_id"])
    assert done.wait(timeout=2.0)
    assert completions[-1][1] == "cancelled"
    assert coffee._order_in_progress is False

    # New make / try_make while stopped must be rejected until start() is called.
    with pytest.raises(RuntimeError, match="shutting down"):
        bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
    with pytest.raises(RuntimeError, match="shutting down"):
        bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101})

    # 2. Restart and verify stop() while try_make is in flight
    coffee.start()
    done.clear()
    try_result: dict = {}
    try_err: list[Exception] = []

    def run_try_make() -> None:
        try:
            try_result.update(bundle.dispatch("coffee_ops", {"action": "try_make", "ops_password": "ops_pw", "incafe_make_config_id": 101}))
        except Exception as exc:
            try_err.append(exc)

    t2 = threading.Thread(target=run_try_make)
    t2.start()
    assert try_entered.wait(timeout=2.0)
    coffee.stop()
    try_release.set()
    t2.join(timeout=3.0)
    assert not try_err
    coffee.response_sent(try_result["action_id"])
    assert done.wait(timeout=2.0)
    assert completions[-1][1] == "cancelled"
    assert coffee._order_in_progress is False

def test_price_overrides_survive_restart_and_failed_write(tmp_path, monkeypatch):
    monkeypatch.setenv("ARMCAFE_PRICES_DIR", str(tmp_path))
    monkeypatch.setenv("ARMCAFE_PRICE_OVERRIDES_JSON", '{"拿铁": 5}')

    def plugin():
        return CoffeePlugin({"coffee": {"ops_password": "ops_pw"}})

    first = plugin()
    bundle = DriverBundle([first])
    result = bundle.dispatch("coffee_ops", {
        "action": "set_price", "goods_name": "拿铁", "price": 2.5, "ops_password": "ops_pw",
    })
    assert result["persisted"] is True
    bundle.dispatch("coffee_ops", {
        "action": "set_price", "goods_name": "101", "price": 4, "ops_password": "ops_pw",
    })
    assert plugin().price_overrides_snapshot()["by_id"] == {"101": 4}
    assert plugin().price_overrides_snapshot()["by_name"] == {"拿铁": 2.5}
    with monkeypatch.context() as patch:
        def fail_replace(*args):
            raise OSError("disk write failed")
        patch.setattr(Path, "replace", fail_replace)
        with pytest.raises(ValueError, match="persist"):
            first.set_price_override("拿铁", 3)
        assert first.price_overrides_snapshot()["by_name"] == {"拿铁": 2.5}
    assert plugin().price_overrides_snapshot()["by_name"] == {"拿铁": 2.5}
    bundle.dispatch("coffee_ops", {"action": "clear_price", "ops_password": "ops_pw"})
    assert plugin().price_overrides_snapshot()["count"] == 0

def test_damaged_prices_keep_driver_available_and_block_unpriced_orders(tmp_path, monkeypatch):
    monkeypatch.setenv("ARMCAFE_PRICES_DIR", str(tmp_path))
    path = tmp_path / "armcafe.json"
    path.write_text("{", encoding="utf-8")
    coffee = CoffeePlugin({})
    bundle = DriverBundle([coffee])
    assert bundle.dispatch("coffee_maker", {})["state"] == "idle"
    assert bundle.dispatch("coffee_ops", {})["state"] == "idle"
    with pytest.raises(ValueError, match="Price overrides unavailable"):
        coffee._resolve_effective_price(101, "拿铁", 10)
    assert path.read_text(encoding="utf-8") == "{"
    coffee.clear_price_override()
    assert coffee._resolve_effective_price(101, "拿铁", 10) == 10

def test_menu_keeps_choices_after_single_timeout_then_expires(monkeypatch):
    requester, _ = _make_fake_coffee_requester()
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)
    changed = threading.Event()
    coffee = CoffeePlugin(cfg, client=client, tools_changed=changed.set)
    assert coffee._refresh_menu()["count"] == 2
    changed.clear()
    before = next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]["goods_name"]

    def timeout(**kwargs):
        raise TimeoutError("test timeout")

    monkeypatch.setattr(client, "query_materials", timeout)
    assert coffee._refresh_menu()["stale"] is True
    assert next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]["goods_name"] == before
    assert not changed.is_set()
    coffee._last_menu_success -= 16
    assert coffee._refresh_menu()["count"] == 0
    assert changed.is_set()

def test_sale_actions_check_password_update_portal_record_and_refresh_choices():
    records = {
        101: {"mcUUID": "mc_latte", "corpUUID": "corp_001", "status": "ON", "price": 18},
        102: {"mcUUID": "mc_amer", "corpUUID": "corp_001", "status": "OFF", "price": 12},
    }
    writes = []
    fail_refresh = False
    base, _ = _make_fake_coffee_requester()

    def requester(url, payload, headers, timeout):
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            if fail_refresh and len(writes) == 2:
                raise TimeoutError("refresh failed")
            status = "ON" if payload["state"] else "OFF"
            return {"code": 200, "result": [
                {"id": key, "mcUUID": row["mcUUID"], "goodsName": "拿铁", "price": row["price"]}
                for key, row in records.items() if row["status"] == status
            ]}
        if url.endswith("/armbot/makeConfig/queryPage"):
            assert payload["equipmentId"] == 12
            return {"code": 200, "result": {"list": list(records.values())}}
        if url.endswith("/armbot/makeConfig/update"):
            writes.append(payload)
            key = next(key for key, row in records.items() if row["mcUUID"] == payload["mcUUID"])
            records[key] = dict(payload)
            return {"code": 200}
        return base(url, payload, headers, timeout)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    changed = threading.Event()
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester), tools_changed=changed.set)
    bundle = DriverBundle([coffee])

    def options():
        props = next(t for t in coffee.get_tools() if t["name"] == "coffee_ops")["inputSchema"]["properties"]
        return props["on_sale_drink"]["enum"], props["off_sale_drink"]["enum"]

    coffee._refresh_menu()
    assert options() == (["", "101"], ["", "102"])
    action = {"action": "set_on_sale", "off_sale_drink": "102"}
    with pytest.raises(ValueError, match="需要密码"):
        bundle.dispatch("coffee_ops", action)
    with pytest.raises(ValueError, match="no longer"):
        bundle.dispatch("coffee_ops", {**action, "off_sale_drink": "101", "ops_password": "ops_pw"})
    assert writes == []
    changed.clear()
    result = bundle.dispatch("coffee_ops", {**action, "ops_password": "ops_pw"})
    assert result["menu_refreshed"] is True
    assert writes == [{"mcUUID": "mc_amer", "corpUUID": "corp_001", "status": "ON", "price": 12}]
    assert changed.is_set()
    assert options() == (["", "101", "102"], [""])

    fail_refresh = True
    result = bundle.dispatch("coffee_ops", {
        "action": "set_off_sale", "on_sale_drink": "102", "ops_password": "ops_pw",
    })
    assert result["sale_state"] == "OFF"
    assert result["menu_refreshed"] is False
    assert records[102]["status"] == "OFF"


def test_make_and_try_make_record_last_order_when_tracking_thread_start_fails(monkeypatch):
    def requester(url: str, payload: dict, headers: dict, timeout: float) -> dict:
        if url.endswith("/user/auth/login"):
            return {"code": 200, "result": {"token": "t", "corpUUID": "c", "mobile": "138", "expire": 86400}}
        if url.endswith("/order/place/isBusy"):
            return {"code": 200, "result": {"status": 200}}
        if url.endswith("/armbot/equipment/material/queryList"):
            return _available_materials()
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {"code": 200, "result": [{"id": 101, "mcUUID": "mc1", "nameCn": "拿铁", "price": 18.0}]}
        if url.endswith("/order/place/create"):
            return {
                "code": 200,
                "result": {"orderCode": "ORD-ORPHAN", "orderUUID": "ou-orphan", "items": [{"otdUUID": "otd-orphan"}]},
            }
        if url.endswith("/armCafe/operate/tryMake"):
            return {"code": 200, "result": {"ok": True}}
        raise AssertionError(url)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "ops_pw"}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester), notify=lambda *_: None)
    bundle = DriverBundle([coffee])

    def fail_start(self):
        raise RuntimeError("can't start new thread")

    monkeypatch.setattr(threading.Thread, "start", fail_start)
    try:
        with pytest.raises(RuntimeError, match="ORD-ORPHAN.*tracking thread failed to start"):
            bundle.dispatch("coffee_maker", {"action": "make", "goods_name": "拿铁"})
        assert coffee._active_order is None
        assert coffee._order_in_progress is False
        assert coffee._order_thread is None
        assert coffee._last_order is not None
        assert coffee._last_order["status"] == "error"
        assert coffee._last_order["order_code"] == "ORD-ORPHAN"
        assert coffee._last_order["order_uuid"] == "ou-orphan"
        assert coffee._last_order["otd_uuids"] == ["otd-orphan"]
        assert "do not blindly retry" in coffee._last_order["error"]

        with pytest.raises(RuntimeError, match="incafe_make_config_id=101.*tracking thread failed to start"):
            bundle.dispatch("coffee_ops", {"action": "try_make", "incafe_make_config_id": 101, "ops_password": "ops_pw"})
        assert coffee._active_order is None
        assert coffee._order_in_progress is False
        assert coffee._order_thread is None
        assert coffee._last_order is not None
        assert coffee._last_order["kind"] == "try_make"
        assert coffee._last_order["status"] == "error"
        assert coffee._last_order["incafe_make_config_id"] == 101
        assert coffee._last_order["equipment_id"] == 12
        assert "do not blindly retry" in coffee._last_order["error"]
    finally:
        coffee.stop()


def test_menu_poll_loop_backs_off_when_unchanged_and_resets_on_change(monkeypatch):
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    requester, _ = _make_fake_coffee_requester()
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    waits: list[float] = []
    poll_count = [0]

    class FakeStopEvent:
        def is_set(self) -> bool:
            return False

        def wait(self, timeout: float) -> bool:
            waits.append(timeout)
            return len(waits) > 8

    def fake_refresh(*, stop_event=None):
        poll_count[0] += 1
        # Simulate a menu change on the 6th poll (after reaching 30s cap).
        if poll_count[0] == 6:
            coffee._menu_changed()
        return {"count": 1, "menu": []}

    monkeypatch.setattr(coffee, "_refresh_menu", fake_refresh)
    coffee._menu_poll_loop(FakeStopEvent())
    # 1 -> 2 -> 4 -> 8 -> 16 -> 30 (change on 6th poll) -> reset to 1 -> 2 -> 4
    assert waits == [1.0, 2.0, 4.0, 8.0, 16.0, 30.0, 1.0, 2.0, 4.0]


def test_info_surfaces_acp_readiness(tmp_path, monkeypatch):
    import qarmbot.armcafe.coffee_plugin as cp_mod

    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678")
    coffee = CoffeePlugin({"coffee": {"account": "u", "password": "p", "equipment_id": 12}})
    bundle = DriverBundle([coffee])
    for card in ("coffee_maker", "coffee_ops"):
        info = bundle.dispatch(card, {"action": "info"})
        assert info["acp_ready"] is False
        assert "AGENT_CORE_CA_CERT" in info["acp_error"]

    cert = tmp_path / "cert.pem"
    cert.write_text("dummy", encoding="utf-8")
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    for card in ("coffee_maker", "coffee_ops"):
        info = bundle.dispatch(card, {"action": "info"})
        assert info["acp_ready"] is False
        assert "valid AGENT_CORE_CA_CERT" in info["acp_error"]

    monkeypatch.setattr(cp_mod.ssl, "create_default_context", lambda cafile=None: None)
    for card in ("coffee_maker", "coffee_ops"):
        info = bundle.dispatch(card, {"action": "info"})
        assert info["acp_ready"] is True
        assert info["acp_error"] is None


def test_reconfigure_wakes_backed_off_menu_poller_immediately():
    refreshed_eq13 = threading.Event()
    base, _ = _make_fake_coffee_requester()

    def requester(url, payload, headers, timeout):
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            eq_id = payload.get("equipmentId")
            if eq_id == 13:
                if payload.get("state") == 1:
                    refreshed_eq13.set()
                    return {"code": 200, "result": [{"id": 201, "mcUUID": "mc201", "goodsName": "美式", "price": 12.0}]}
                return {"code": 200, "result": []}
        return base(url, payload, headers, timeout)

    # Use a long poll interval (30s) so the test proves config wakes the sleeping poller immediately.
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "menu_poll_interval_s": 30.0}}
    coffee = CoffeePlugin(cfg, client=CoffeeApiClient(cfg, requester=requester))
    bundle = DriverBundle([coffee])
    try:
        bundle.dispatch("coffee_maker", {"action": "start"})
        bundle.dispatch("coffee_ops", {"action": "config", "equipment_id": 13})
        assert refreshed_eq13.wait(timeout=2.0)
        # Wait briefly for _refresh_menu to finish updating _last_menu.
        deadline = time.time() + 2.0
        while time.time() < deadline:
            props = next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]
            if "美式" in props["goods_name"]["enum"]:
                break
            time.sleep(0.02)
        props = next(t for t in coffee.get_tools() if t["name"] == "coffee_maker")["inputSchema"]["properties"]
        assert "美式" in props["goods_name"]["enum"]
    finally:
        coffee.stop()


def test_make_batch_skips_top_level_image_upload_when_entries_provide_own_images(monkeypatch):
    uploads: list[str] = []
    base, _ = _make_fake_coffee_requester()

    def requester(url, payload, headers, timeout):
        if url.endswith("/armbot/armCafe/makeConfig/queryList"):
            return {
                "code": 200,
                "result": [
                    {
                        "id": 105,
                        "mcUUID": "mc105",
                        "name": "printable_beverage",
                        "goodsName": "印花拿铁",
                        "price": 22.0,
                    }
                ],
            }
        return base(url, payload, headers, timeout)

    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12}}
    client = CoffeeApiClient(cfg, requester=requester)

    def fake_upload(*, file_path=None, image_base64=None, filename=None):
        uploads.append(str(image_base64 or file_path))
        return f"https://cdn.example.com/art_{len(uploads)}.png"

    monkeypatch.setattr(client, "upload_print_image", fake_upload)
    coffee = CoffeePlugin(cfg, client=client, notify=lambda *_: None)
    resolved, total_cups = coffee._resolve_order_items(
        {
            "action": "make_batch",
            "print_image_base64": "TOP_LEVEL_UNUSED",
            "items": [
                {"goods_name": "印花拿铁", "count": 1, "print_image_base64": "ENTRY_1"},
                {"goods_name": "印花拿铁", "count": 1, "print_image_base64": "ENTRY_2"},
            ],
        },
        machine_status=200,
    )
    assert total_cups == 2
    assert uploads == ["ENTRY_1", "ENTRY_2"]
    assert [item["flower"] for item in resolved] == [
        "https://cdn.example.com/art_1.png",
        "https://cdn.example.com/art_2.png",
    ]


def test_device_operation_lists_stay_in_sync():
    from qarmbot.armcafe.coffee_client import SIMPLE_DEVICE_OPERATIONS
    from qarmbot.armcafe.coffee_ops import HARDWARE_OP_ALLOWED_STATUSES
    from qarmbot.armcafe.coffee_schemas import _OPERATION_OPTIONS

    schema_ops = {opt["const"] for opt in _OPERATION_OPTIONS}
    assert schema_ops == SIMPLE_DEVICE_OPERATIONS
    assert SIMPLE_DEVICE_OPERATIONS.issubset(HARDWARE_OP_ALLOWED_STATUSES.keys())


def test_emit_completion_records_acp_acknowledged_in_last_order(monkeypatch):
    import qarmbot.armcafe.coffee_plugin as cp_mod

    coffee = CoffeePlugin({"coffee": {"account": "u", "password": "p", "equipment_id": 12}})
    coffee._last_order = {"action_id": "act_fail", "status": "completed"}
    coffee._completion_gate.open("act_fail")
    coffee._completion_gate.release("act_fail")
    monkeypatch.setattr(cp_mod, "acp_notify", lambda *args, **kwargs: False)

    assert coffee._emit_completion("act_fail", "completed", {"ok": True}) is False
    assert coffee._last_order["acp_acknowledged"] is False

    coffee._last_order = {"action_id": "act_ok", "status": "completed"}
    coffee._completion_gate.open("act_ok")
    coffee._completion_gate.release("act_ok")
    monkeypatch.setattr(cp_mod, "acp_notify", lambda *args, **kwargs: True)

    assert coffee._emit_completion("act_ok", "completed", {"ok": True}) is True
    assert coffee._last_order["acp_acknowledged"] is True


def test_config_error_does_not_overwrite_ops_password():
    cfg = {"coffee": {"account": "u", "password": "p", "equipment_id": 12, "ops_password": "original_pw"}}
    coffee = CoffeePlugin(cfg)
    bundle = DriverBundle([coffee])
    with pytest.raises(ValueError):
        bundle.dispatch("coffee_ops", {"action": "config", "ops_password": "new_pw", "equipment_id": "not_an_int"})
    coffee.verify_ops_password("original_pw")
    with pytest.raises(ValueError, match="密码错误"):
        coffee.verify_ops_password("new_pw")
