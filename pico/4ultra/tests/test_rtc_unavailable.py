"""Offline offer admission. No WebRTC peer, socket or device is needed."""
import asyncio
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest


def test_missing_rtc_dependency_preserves_ticket_and_current_peer(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    monkeypatch.setitem(sys.modules, "aiortc", None)
    from ext_vr.rtc import RtcManager, RtcRequestError

    runtime, verifier, peer = Mock(), Mock(), Mock()
    manager = RtcManager(runtime, verifier)
    manager._peers.add(peer)
    with pytest.raises(RtcRequestError) as invalid:
        asyncio.run(manager.accept_offer({}))
    assert (invalid.value.status, invalid.value.code) == (400, "invalid_offer")
    with pytest.raises(RtcRequestError) as unavailable:
        asyncio.run(manager.accept_offer({"type": "offer", "sdp": "test", "ticket": "test"}))
    assert (unavailable.value.status, unavailable.value.code) == (503, "rtc_unavailable")
    assert isinstance(unavailable.value.__cause__, ImportError)
    assert not runtime.mock_calls
    verifier.verify_and_consume.assert_not_called()
    peer.close.assert_not_called()
    assert manager._peers == {peer}
