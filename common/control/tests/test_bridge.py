"""Tests for the shared signed Core-to-vendor velocity bridge contract."""
import unittest

from common.control.bridge import sign_frame, validate_frame


TOKEN = "q1-test-bridge-token-that-is-at-least-32-bytes"


def frame(**overrides):
    return {"schema": "phanthy.q1.velocity/1", "source": "primebot-q1-loco-servo",
            "seq": 7, "stamp_ms": 10_000, "obs_stamp_ms": 9_900,
            "ttl_ms": 500, "values": [0.2, 0.0, -0.2], **overrides}


class BridgeProtocolTest(unittest.TestCase):
    def test_signed_fresh_frame_is_accepted(self):
        signed = sign_frame(frame(), TOKEN)
        self.assertIsNone(validate_frame(signed, TOKEN, now_ms=10_100))

    def test_tampered_frame_and_wrong_secret_are_rejected(self):
        signed = sign_frame(frame(), TOKEN)
        signed["values"][0] = 0.25
        self.assertIn("signature mismatch", validate_frame(signed, TOKEN, now_ms=10_100))
        wrong_secret = "different-token-with-at-least-32-chars"
        self.assertIn("signature mismatch", validate_frame(sign_frame(frame(), TOKEN),
                                                             wrong_secret, now_ms=10_100))

    def test_expired_future_and_over_limit_frames_are_rejected(self):
        self.assertIn("expired", validate_frame(sign_frame(frame(), TOKEN),
                                                  TOKEN, now_ms=10_501))
        future = sign_frame(frame(stamp_ms=11_000, obs_stamp_ms=11_000), TOKEN)
        self.assertIn("future", validate_frame(future, TOKEN, now_ms=10_000))
        overspeed = sign_frame(frame(values=[0.31, 0.0, 0.0]), TOKEN)
        self.assertIn("envelope", validate_frame(overspeed, TOKEN, now_ms=10_100))
        oversized = sign_frame(frame(values=[10**4000, 0.0, 0.0]), TOKEN)
        self.assertIn("values are invalid", validate_frame(oversized, TOKEN, now_ms=10_100))


if __name__ == "__main__":
    unittest.main()
