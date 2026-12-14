"""ROS-free tests for the authenticated Core-to-vendor velocity bridge."""
import json
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]
REPO = Q1.parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(REPO))

from common.control.bridge import sign_frame
from velocity_bridge import Q1VelocityBridge


TOKEN = "q1-test-bridge-token-that-is-at-least-32-bytes"


def fresh_frame():
    now_ms = time.time_ns() // 1_000_000
    return {
        "schema": "phanthy.q1.velocity/1",
        "source": "primebot-q1-loco-servo",
        "seq": 1,
        "stamp_ms": now_ms,
        "obs_stamp_ms": now_ms,
        "ttl_ms": 500,
        "values": [0.1, 0.0, 0.05],
    }


class Q1VelocityBridgeTest(unittest.TestCase):
    def setUp(self):
        self.link = Mock()
        self.bridge = Q1VelocityBridge(SimpleNamespace(), self.link, token=TOKEN)

    def test_authenticated_fresh_frame_is_forwarded_to_vendor_link(self):
        signed = sign_frame(fresh_frame(), TOKEN)

        self.bridge._receive(SimpleNamespace(data=json.dumps(signed)))

        self.link.offer_velocity.assert_called_once_with(signed)
        self.assertEqual(self.bridge.rejected, 0)

    def test_rejected_frame_is_not_forwarded_to_vendor_link(self):
        tampered = sign_frame(fresh_frame(), TOKEN)
        tampered["values"][0] = 0.2

        self.bridge._receive(SimpleNamespace(data=json.dumps(tampered)))

        self.link.offer_velocity.assert_not_called()
        self.assertEqual(self.bridge.rejected, 1)


if __name__ == "__main__":
    unittest.main()
