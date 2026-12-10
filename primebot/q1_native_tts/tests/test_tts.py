import json
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
import main, tts  # noqa: E402


@pytest.fixture
def card(monkeypatch):
    requests = [NS(header=NS(header=NS()), tts_req=NS(priority_level=NS())),
                NS(request=NS(header=NS())), NS(request=NS(header=NS()), audio_volume=0)]
    clients = [Mock() for _ in requests]
    services = {name: NS(Request=Mock(return_value=req)) for name, req in zip(tts.SERVICES.values(), requests)}
    monkeypatch.setitem(sys.modules, "aimdk_msgs", NS(srv=NS(**services)))
    ros = Mock()
    node = ros.rclpy.create_node.return_value
    node.create_client.side_effect = clients
    node.get_clock.return_value.now.return_value.to_msg.return_value = "stamp"
    for client in clients:
        client.wait_for_service.return_value = True
        client.call_async.return_value.add_done_callback.side_effect = lambda cb: cb(None)
    return tts.NativeTtsCard(ros), clients, requests


def test_contract_and_lifecycle(card):
    plugin, clients, _ = card
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-resource"] == "mouth" and schema["x-hooks"] == {"on_notify": {"action": "speak"}}
    assert schema["properties"]["voice"]["type"] == ["integer", "string"]
    assert schema["x-action-params"]["speak"]["params"] == ["text", "voice"]
    assert plugin.dispatch("start", {}) == {"state": "ready"}
    assert plugin.dispatch("stop", {}) == {"state": "idle"}
    assert plugin.dispatch("speak", {"text": "Hi", "voice": "0"})["error"] == "stopped"
    assert all(not client.call_async.called for client in clients)


@pytest.mark.parametrize("action,args,index,status,success,volume,error,uncertain", [
    ("speak", {"text": "Hi", "voice": "0"}, 0, 0, True, 0, None, None),
    ("speak", {"text": "Hi"}, 0, 0, False, 0, "vendor_rejected", False),
    ("speak", {"text": "Hi"}, 0, 2, True, 0, "inconsistent_vendor_response", True),
    ("get_volume", {}, 1, 1, True, 33, None, None),
    ("set_volume", {"volume": 40}, 2, 1, True, 40, None, None),
    ("set_volume", {"volume": 40}, 2, 1, True, 33, "volume_not_applied", True),
])
def test_request_and_reply(card, action, args, index, status, success, volume, error, uncertain):
    plugin, clients, requests = card
    plugin.start()
    header = NS(header=NS(code=0), status=NS(value=status), message="")
    clients[index].call_async.return_value.result.return_value = NS(
        header=header, response=header, tts_resp=NS(is_success=success, error_message="no"), audio_volume=volume)
    result = plugin.dispatch(action, args)
    assert (result.get("error"), result.get("execution_uncertain")) == (error, uncertain)
    req = requests[index]
    clients[index].call_async.assert_called_once_with(req)
    if index == 0:
        assert (req.header.header.stamp, req.tts_req.text, req.tts_req.priority_level.value) == ("stamp", "Hi", 6)
        if not error:
            assert result["accepted"] and result["completion_level"] == "vendor_acceptance"
    else:
        assert req.request.header.stamp == "stamp" and result["volume"] == volume
        if index == 2:
            assert req.audio_volume == 40


def test_service_and_response_timeout_never_retry(card, monkeypatch):
    plugin, (client, *_), _ = card
    plugin.start()
    args = {"text": "Hi"}
    client.wait_for_service.return_value = False
    result = plugin.dispatch("speak", args)
    assert (result["error"], result["execution_uncertain"]) == ("service_unavailable", False)
    client.wait_for_service.assert_called_once_with(timeout_sec=5)
    client.call_async.assert_not_called()
    client.wait_for_service.return_value = True
    event = Mock()
    event.wait.return_value = False
    monkeypatch.setattr(tts.threading, "Event", lambda: event)
    result = plugin.dispatch("speak", args)
    assert (result["error"], result["execution_uncertain"]) == ("response_timeout", True)
    event.wait.assert_called_once_with(8)
    client.call_async.assert_called_once()
    client.call_async.return_value.cancel.assert_called_once()


@pytest.mark.parametrize("route,wired,error", [
    ({"dev": "eno1", "prefsrc": "10.1.1.99"}, True, None),
    ({"dev": "eno1", "prefsrc": "10.1.1.99"}, False, "No direct wired route"),
    ({"dev": "eno1", "prefsrc": "10.1.1.99", "gateway": "10.1.1.1"}, True, "No direct wired route"),
    ({"type": "unreachable"}, True, "No direct wired route"),
    ({"type": "local", "dev": "lo"}, True, None),
])
def test_vendor_profile(monkeypatch, tmp_path, route, wired, error):
    xml = tmp_path / "vendor.xml"
    xml.write_text(f'<profiles xmlns="{main.FASTRTPS_NS}"><transport_descriptors><transport_descriptor>'
                   '<transport_id>aimdk_udp_transport</transport_id></transport_descriptor>'
                   '</transport_descriptors></profiles>')
    nic = tmp_path / "net" / "eno1"
    (nic / "device").mkdir(parents=True)
    (nic / "type").write_text("1" if wired else "0")
    (nic / "carrier").write_text("1")
    monkeypatch.setattr(main.subprocess, "check_output", lambda *a, **k: json.dumps([route]))
    monkeypatch.setattr(main, "Path", lambda p: tmp_path / "net" if p == "/sys/class/net" else Path(p))
    if error:
        with pytest.raises(RuntimeError, match=error):
            with main.vendor_profile(xml):
                pass
    else:
        with main.vendor_profile(xml) as profile:
            assert ("10.1.1.99" in Path(profile).read_text()) is (route.get("type") != "local" and wired)

