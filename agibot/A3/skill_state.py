"""Subscribe to the A3 MDU's AimRT SkillPilotState channel."""

import struct
import time
from uuid import uuid4


TOPIC = "/channel/%2Fskill%2Fpilot%2Fstate/pb%3Aaimdk.protocol.SkillPilotState"
INVALID_LOG_INTERVAL_S = 60.0


def protobuf_payload(packet):
    """Remove AimRT's serialization tag and length-prefixed metadata."""
    if not packet or packet[:3] != b"\x02pb" or len(packet) < 4:
        raise ValueError("expected an AimRT protobuf channel packet")
    offset = 4
    for _ in range(2 * packet[3]):
        if offset + 2 > len(packet):
            raise ValueError("truncated AimRT metadata")
        (size,) = struct.unpack_from("<H", packet, offset)
        offset += 2 + size
    if offset >= len(packet):
        raise ValueError("missing AimRT protobuf payload")
    return packet[offset:]


class SkillStateSubscriber:
    def __init__(self, host, on_payload, on_disconnect):
        import paho.mqtt.client as mqtt

        self.host = host
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"a3-skill-state-{uuid4().hex[:12]}")
        self.client.on_connect = self._connected
        self.client.on_disconnect = lambda *_: on_disconnect()
        self.client.on_message = self._receive
        self._on_payload = on_payload
        self._invalid_count = 0
        self._invalid_logged_at = 0.0

    def start(self):
        self.client.connect_async(self.host, 1883, keepalive=10)
        self.client.loop_start()

    def close(self):
        self.client.disconnect()
        self.client.loop_stop()

    def _connected(self, client, _userdata, _flags, reason, _properties):
        if reason.is_failure:
            print(f"[skill_state] MQTT connection rejected: {reason}", flush=True)
            return
        rc, _ = client.subscribe(TOPIC, qos=0)
        if rc:
            print(f"[skill_state] MQTT subscribe failed: {rc}", flush=True)

    def _receive(self, _client, _userdata, message):
        if message.topic != TOPIC or message.retain:
            return
        try:
            self._on_payload(protobuf_payload(message.payload))
        except ValueError as exc:
            # Rate-limited rather than once ever: a frame layout that changes
            # later must not go silent after the first sample of the old shape.
            self._invalid_count += 1
            now = time.monotonic()
            if now - self._invalid_logged_at >= INVALID_LOG_INTERVAL_S:
                print(f"[skill_state] invalid status packet ({self._invalid_count} so far): {exc}",
                      flush=True)
                self._invalid_logged_at = now
