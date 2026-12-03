"""Synchronous JSON RPC over the AimRT MQTT backend."""

import json
import struct
import time
from urllib.parse import quote_plus
from uuid import uuid4


class AimrtMqttError(RuntimeError):
    """The broker or AimRT backend did not return a successful RPC reply."""


class AimrtMqttRpc:
    def __init__(self, host, port, timeout, server_id=""):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.server_id = server_id

    def call(self, service, method, payload):
        import paho.mqtt.client as mqtt

        function = quote_plus(f"/aimdk.protocol.{service}/{method}")
        client_id = f"a3-{uuid4().hex}"
        response_topic = f"aimrt_rpc_rsp/{client_id}/{function}"
        target = f"{quote_plus(self.server_id)}/" if self.server_id else ""
        request_topic = f"aimrt_rpc_req/{target}{function}"

        # AimRT uses length-prefixed strings and little-endian integers in its
        # MQTT payload. Each call has its own topic, so request ID 1 is unique
        # for that connection, including when the driver dispatches concurrently.
        request_id = 1
        serialization = b"\x04json"
        reply_address = response_topic.encode("ascii")
        metadata_key = b"aimrt-from_mqtt_client"
        metadata_value = client_id.encode("ascii")
        packet = (
            serialization + bytes([len(reply_address)]) + reply_address
            + struct.pack("<IBH", request_id, 1, len(metadata_key)) + metadata_key
            + struct.pack("<H", len(metadata_value)) + metadata_value
            + json.dumps(payload, separators=(",", ":")).encode("utf-8")
        )

        response = None
        failure = None
        published = False

        def on_connect(client, _userdata, _flags, reason, _properties):
            nonlocal failure
            if reason.is_failure:
                failure = f"broker rejected connection: {reason}"
            elif client.subscribe(response_topic, qos=2)[0] != mqtt.MQTT_ERR_SUCCESS:
                failure = "could not subscribe to the reply topic"

        def on_subscribe(client, _userdata, _mid, reasons, _properties):
            nonlocal failure, published
            if not reasons or any(reason.is_failure for reason in reasons):
                failure = "broker rejected the reply subscription"
                return
            published = client.publish(request_topic, packet, qos=2).rc == mqtt.MQTT_ERR_SUCCESS
            if not published:
                failure = "could not publish the request"

        def on_message(_client, _userdata, message):
            nonlocal response, failure
            if not published or message.retain or message.topic != response_topic:
                return
            raw = message.payload
            if not raw or len(raw) < 1 + raw[0] + 8:
                failure = "truncated AimRT reply"
                return
            offset = 1 + raw[0]
            received_id, status = struct.unpack_from("<II", raw, offset)
            if received_id != request_id:
                return
            if status:
                failure = f"AimRT status {status}"
            elif raw[1:offset] != b"json":
                failure = "unexpected AimRT reply serialization"
            else:
                try:
                    response = json.loads(raw[offset + 8:])
                    if not isinstance(response, dict):
                        failure = "AimRT reply must be a JSON object"
                except ValueError:
                    failure = "invalid JSON in AimRT reply"

        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id,
                             reconnect_on_failure=False)
        client.connect_timeout = self.timeout
        client.on_connect = on_connect
        client.on_subscribe = on_subscribe
        client.on_message = on_message
        label = f"{service}/{method} over MQTT at {self.host}:{self.port}"
        deadline = time.monotonic() + self.timeout
        try:
            result = client.connect(self.host, self.port)
            while result == mqtt.MQTT_ERR_SUCCESS and response is None and failure is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    if published:
                        raise AimrtMqttError(f"{label}: reply timed out; command outcome unknown")
                    raise AimrtMqttError(f"{label}: broker setup timed out")
                result = client.loop(timeout=remaining)
            if failure is not None:
                raise AimrtMqttError(f"{label}: {failure}")
            if response is None:
                detail = mqtt.error_string(result)
                if published:
                    detail += "; command outcome unknown"
                raise AimrtMqttError(f"{label}: {detail}")
            return response
        except OSError as exc:
            detail = "; command outcome unknown" if published else ""
            raise AimrtMqttError(f"{label}: {exc}{detail}") from exc
        finally:
            client.disconnect()
