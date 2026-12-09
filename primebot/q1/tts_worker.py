"""One vendor service request in its own process, separate from Core DDS."""
from __future__ import annotations

import contextlib
import json
import os
import sys
import uuid

from tts_transport import RESULT_PREFIX, failure

SERVICE_NAMES = {"speak": "PlayTts", "get_volume": "GetVolume", "set_volume": "SetVolume"}


def make_request(service, action, args, stamp):
    request = service.Request()
    if action == "speak":
        request.header.header.stamp = stamp
        request.tts_req.text = args["text"]
        request.tts_req.priority_level.value = 6  # SDK INTERACTION_L6
        request.tts_req.priority_weight = 0
        request.tts_req.domain = "motus_q1_native_tts"
        request.tts_req.trace_id = "q1-tts-" + uuid.uuid4().hex
        request.tts_req.is_interrupted = False
    else:
        request.request.header.stamp = stamp
        if action == "set_volume":
            request.audio_volume = args["volume"]
    return request


def interpret_response(action, args, request, response, raw):
    if action == "speak":
        result = response.tts_resp
        trace = request.tts_req.trace_id
        if result.trace_id and result.trace_id != trace:
            return failure("trace_mismatch", "Vendor returned a different trace ID; do not retry", action,
                           trace_id=trace, vendor_response=raw)
        # Firmware leaves CommonResponse UNKNOWN even when is_success is true.
        # Do not reject the observed successful response just because status=0.
        if not result.is_success:
            return failure("vendor_rejected", result.error_message or response.header.message
                           or "Vendor rejected speech", action, execution_uncertain=False,
                           accepted=False, trace_id=trace, vendor_response=raw)
        if response.header.status.value not in (0, 1) or response.header.header.code != 0:
            return failure("inconsistent_vendor_response", "Speech flag and vendor status disagree; do not retry",
                           action, trace_id=trace, vendor_response=raw)
        return {"ret": 0, "text": args["text"], "accepted": True,
                "completion_level": "vendor_acceptance", "trace_id": trace,
                "estimated_duration_ms": result.estimated_duration, "vendor_response": raw}
    common = response.response
    if common.status.value != 1 or common.header.code != 0:  # SDK CommonState.SUCCESS
        return failure("vendor_error", common.message or "Volume service did not report SUCCESS", action,
                       vendor_response=raw)
    volume = response.audio_volume
    if not 0 <= volume <= 100:
        return failure("invalid_volume_response", "Vendor returned volume outside 0-100", action,
                       vendor_response=raw)
    if action == "set_volume" and volume != args["volume"]:
        return failure("volume_not_applied", "Vendor reported a different volume", action,
                       volume=volume, vendor_response=raw)
    return {"ret": 0, "volume": volume, "vendor_response": raw}


def execute(node, rclpy, service, action, args, convert):
    client = node.create_client(service, "/aimdk_5Fmsgs/srv/" + SERVICE_NAMES[action])
    if not client.wait_for_service(timeout_sec=5):
        return failure("service_unavailable", "Vendor service was not discovered within 5 seconds", action,
                       execution_uncertain=False)
    request = make_request(service, action, args, node.get_clock().now().to_msg())
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if not future.done():
        return failure("response_timeout", "No response within 8 seconds; request will not be retried", action,
                       **({"trace_id": request.tts_req.trace_id} if action == "speak" else {}))
    response = future.result()
    if response is None:
        return failure("empty_response", "Vendor returned no response; request will not be retried", action)
    return interpret_response(action, args, request, response, convert(response))


def run(payload, domain):
    action, args = payload["action"], payload["arguments"]
    if action not in SERVICE_NAMES:
        raise ValueError("Unsupported native speech action")
    import rclpy
    from aimdk_msgs import srv
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sdk_network import vendor_node

    service = getattr(srv, SERVICE_NAMES[action])
    with vendor_node("q1_tts_rpc_" + str(os.getpid()), domain) as node:
        return execute(node, rclpy, service, action, args, message_to_ordereddict)


if __name__ == "__main__":
    payload = json.load(sys.stdin)
    try:
        with contextlib.redirect_stdout(sys.stderr):
            result = run(payload, int(sys.argv[1]))
    except Exception as exc:
        result = failure("sdk_error", type(exc).__name__ + ": " + str(exc), payload.get("action"))
    print(RESULT_PREFIX + json.dumps(result, ensure_ascii=False), flush=True)
