import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from primebot.q1_native_tts import tts


@pytest.mark.parametrize("action,args,status,success,volume,error", [
    ("speak", {"text": "Hi", "voice": "0"}, 0, True, 0, None),
    ("speak", {"text": "Hi"}, 0, False, 0, "vendor_rejected"),
    ("speak", {"text": "Hi"}, 2, True, 0, "inconsistent_vendor_response"),
    ("speak", {"text": "Hi"}, 0, True, 0, "service_unavailable"),
    ("speak", {"text": "Hi"}, 0, True, 0, "response_timeout"),
    ("get_volume", {}, 1, True, 33, None),
    ("set_volume", {"volume": 40}, 1, True, 40, None),
    ("set_volume", {"volume": 40}, 1, True, 33, "volume_not_applied"),
])
def test_tts(monkeypatch, action, args, status, success, volume, error):
    speech = action == "speak"
    request = (NS(header=NS(header=NS()), tts_req=NS(priority_level=NS())) if speech
               else NS(request=NS(header=NS()), audio_volume=0))
    services = {name: NS(Request=Mock(return_value=request if key == action else None))
                for key, name in tts.SERVICES.items()}
    monkeypatch.setitem(sys.modules, "aimdk_msgs", NS(srv=NS(**services)))
    kind = services[tts.SERVICES[action]]
    ros, client, event = Mock(), Mock(srv_type=kind), Mock()
    monkeypatch.setattr(tts.threading, "Event", lambda: event)
    node = ros.rclpy.create_node.return_value
    node.create_client.side_effect = lambda service, _: client if service is kind else Mock(srv_type=service)
    node.get_clock.return_value.now.return_value.to_msg.return_value = "stamp"
    client.wait_for_service.return_value = error != "service_unavailable"
    event.wait.return_value = error != "response_timeout"
    header = NS(header=NS(code=0), status=NS(value=status), message="")
    future = client.call_async.return_value
    future.done.return_value = action == "get_volume"
    future.add_done_callback.side_effect = lambda cb: cb(None) if event.wait.return_value else None
    future.result.return_value = NS(header=header, response=header, audio_volume=volume,
                                    tts_resp=NS(is_success=success, error_message="no"))
    card = tts.NativeTtsCard(ros)
    assert card.PREFIX == card.get_tool()["name"] == "tts"
    assert card.dispatch("start", {}) == {"state": "ready"}
    result = card.dispatch(action, args)
    assert result.get("error") == error
    if error:
        assert result["execution_uncertain"] is (error not in {"vendor_rejected", "service_unavailable"})
    client.wait_for_service.assert_called_once_with(timeout_sec=5)
    assert client.call_async.call_count == int(error != "service_unavailable")
    if client.call_async.called:
        client.call_async.assert_called_once_with(request)
        assert event.wait.call_args_list == ([] if action == "get_volume" else [((8,), {})])
        assert future.cancel.call_count == int(error == "response_timeout")
        if speech:
            assert (request.header.header.stamp, request.tts_req.text, request.tts_req.priority_level.value) == ("stamp", "Hi", 6)
            assert error or (result["accepted"] and result["completion_level"] == "vendor_acceptance")
        else:
            assert request.request.header.stamp == "stamp" and result["volume"] == volume
            assert action != "set_volume" or request.audio_volume == 40
    assert card.dispatch("stop", {}) == {"state": "idle"}
    assert card.dispatch(action, args)["error"] == "stopped"
