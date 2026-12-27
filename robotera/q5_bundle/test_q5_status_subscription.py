"""Offline SDK registration and delivery, including Humble's msg-only path."""
import inspect
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

import control_contract
from q5_sdk_client import Q5SdkClient


@pytest.mark.parametrize("with_info", [False, True])
def test_registered_robot_status_keeps_other_callbacks_running(monkeypatch, with_info):
    node, executor = Mock(), Mock()
    policy = NS(BEST_EFFORT=1, RELIABLE=2, KEEP_LAST=3, TRANSIENT_LOCAL=4)
    subscription = NS(CallbackType=NS(WithMessageInfo=1)) if with_info else object
    for name, fake in {
        "rclpy.node": NS(Node=lambda _: node),
        "rclpy.qos": NS(QoSProfile=NS, DurabilityPolicy=policy, HistoryPolicy=policy,
                       ReliabilityPolicy=policy),
        "rclpy.subscription": NS(Subscription=subscription),
        "sensor_msgs.msg": NS(JointState=object, BatteryState=object, Imu=object),
        "lifecycle_msgs.srv": NS(GetState=NS(Request=object)),
        "xbot_common_interfaces.msg": NS(RobotStatus=object),
    }.items():
        monkeypatch.setitem(sys.modules, name, fake)

    client = Q5SdkClient()
    client.start(executor)
    executor.add_node.assert_called_once_with(node)
    callbacks = {call.args[1]: call.args[2] for call in node.create_subscription.call_args_list}
    assert len(callbacks) == 5
    callback = callbacks["/xbot_state"]
    msg = NS(state=4, msg="active")
    assert client.robot_status_has_info is with_info
    if with_info:
        # Jazzy chooses a message-only invocation if a single argument binds.
        with pytest.raises(TypeError):
            inspect.signature(callback).bind(msg)
        callback(msg, NS(source_timestamp=123_456_789))
    else:
        callback(msg)
    status = client.sensor_snapshot("robot_status")
    assert status["message_timestamp_ms"] == (123 if with_info else None)
    assert status["received_at_ms"] > 0
    assert control_contract.q5_is_control_ready(client)[0]
    callbacks["/joint_states"](NS(name=["joint"], position=[.1], velocity=[], effort=[]))
    assert client.snapshot()["joints"] == {"joint": .1}
    estop = NS(state=7, msg="estop")
    if with_info:
        callback(estop, {})
    else:
        callback(estop)
    assert not control_contract.q5_is_control_ready(client)[0]
    assert client.sensor_snapshot("robot_status")["message_timestamp_ms"] is None


@pytest.mark.parametrize("ns", [None, False, 0, -1, 1.2, "123"])
def test_invalid_source_time_does_not_reuse_a_previous_stamp(ns):
    client = Q5SdkClient()
    msg = NS(state=3, msg="ready")
    client._on_robot_status_ros(msg, {"source_timestamp": 100_000_000})
    assert client.sensor_snapshot("robot_status")["message_timestamp_ms"] == 100
    client._on_robot_status_ros(msg, {"source_timestamp": ns})
    assert client.sensor_snapshot("robot_status")["message_timestamp_ms"] is None
