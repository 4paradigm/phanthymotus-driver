"""Run in an isolated ROS network with the container's compiled Q1 messages."""
import json
from pathlib import Path
import sys
import time
from unittest.mock import Mock

import rclpy
import rclpy.executors
from aimdk_msgs.msg import Bms, CommonState, McCommonState, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import GetCurrentInputSource, GetMcAction, SetMcInputSource
from nav_msgs.msg import Odometry
from std_msgs.msg import String

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
from common.vendor_runtime import DriverBundle, DualDomainROS2
from loco_servo import LocoServoCard
from motion import MotionController
from servo_motion import BOTH_NOT_HELD, MOVING, STABLE, ServoMotion, SOURCE


def wait_until(predicate):
    end = time.monotonic() + 5
    while not predicate():
        assert time.monotonic() < end
        time.sleep(.005)


def test_core_subscriber_and_vendor_commands():
    # All vendor endpoints are remapped to test names, even on the private domain.
    topic = "/q1_test/servo"
    remaps = {"/aima/mc/locomotion/velocity": topic}
    services = (GetMcAction, GetCurrentInputSource, SetMcInputSource)
    for service in services:
        remaps[f"/aimdk_5Fmsgs/srv/{service.__name__}"] = f"/q1_test/{service.__name__}"
    rclpy.init(domain_id=117, args=["--ros-args", *[x for pair in remaps.items()
                                                   for x in ("-r", ":=".join(pair))]])
    ros = DualDomainROS2(117, 118)
    robot = rclpy.create_node("mock_q1", context=ros.ctx_robot)
    navi = rclpy.create_node("mock_navi", context=ros.ctx_core)
    ros.executor_robot.add_node(robot)
    ros.executor_core.add_node(navi)
    controller = MotionController()
    engine = ServoMotion(controller)
    state = McCommonState()
    state.action_info.current_action.value = 1002
    state.action_info.action_desc = "BIPED_WALK_RUN"
    state.action_info.status.value = 100
    state.form_state.current_form = 2
    assert state.held_state.BOTH_NOT_HELD == BOTH_NOT_HELD == 1
    assert state.fsm_state.STABLE == STABLE == 2 and state.fsm_state.MOVING == MOVING == 3
    state.held_state.hand_held = BOTH_NOT_HELD
    state.fsm_state.current_state = STABLE
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
    odom.pose.pose.orientation.w = 1.
    battery = Bms(remaining_capacity_percentage=75, status=4)
    records = []
    writes = []
    unknown_add = False

    def on_call(request, response):
        if isinstance(request, GetMcAction.Request):
            response.info = state.action_info
        else:
            response.response.state.value = CommonState.SUCCESS
            if isinstance(request, GetCurrentInputSource.Request):
                response.input_source = state.input_source
            elif request.action.value == McInputAction.INPUTACTION_ADD:
                writes.append("ADD")
                if unknown_add:
                    response.response.state.value = CommonState.UNKNOWN
                    return response
                state.input_source = request.input_source
            else:
                assert request.action.value == McInputAction.INPUTACTION_DELETE
                writes.append("DELETE")
                time.sleep(.18)  # A successful release can take more than 100 ms.
                state.input_source.name = ""
        return response

    for service in services:
        robot.create_service(service, f"/q1_test/{service.__name__}", on_call)
    robot.create_subscription(McLocomotionVelocity, topic, lambda msg: records.append(
        (msg.source, msg.forward_velocity, msg.lateral_velocity, msg.angular_velocity)), 10)
    pub = navi.create_publisher(String, "/q1_test/cmd", 10)
    navi.create_publisher(Odometry, "/camera_rgb/depth", 10)

    def request(kind, packet, timeout, cancelled=None):
        assert kind == "servo"
        assert not cancelled or not cancelled.is_set()
        stamp = robot.get_clock().now().to_msg()
        odom.header.stamp = state.header.stamp = battery.header.stamp = stamp
        controller.observe(state)
        engine.observe_battery(battery)
        engine.observe_odom(odom)
        return engine.handle(*packet, time.monotonic() + timeout * .9)

    card = LocoServoCard(ros, Mock(request=request), True)
    bundle = DriverBundle([card])
    ros.start_spin()
    try:
        wait_until(lambda: all(s.service_is_ready() for s in (controller.mode, controller.source, engine.io.current))
                   and controller.publisher.get_subscription_count())
        call = lambda action, **args: bundle.dispatch("loco_servo", dict(action=action, instance_id="q1", **args))
        bad = call("start", input_topic="/camera_rgb/depth")
        assert bad["state"] == "error" and "String" in bad["message"]
        code = call("info")["confirmation_id"]
        assert call("config", dry_run=False, confirm=True, confirmation_id=code)["confirmation_valid"]
        result = call("start", input_topic="/q1_test/cmd")
        assert result["state"] == "ready", (result.get("message"), result.get("vendor"))
        wait_until(pub.get_subscription_count)
        for seq, (vx, wz) in enumerate(((.2, .2), (.2, -.2), (0., -.2), (0., 0.)), 1):
            time.sleep(.06)
            now = int(time.time() * 1000)
            pub.publish(String(data=json.dumps(dict(schema="motus.control/1", mode="twist", dof=6,
                                                     stamp_ms=now, obs_stamp_ms=now, ttl_ms=300,
                                                     source="mcp__actucore__navi", seq=seq,
                                                     values=[vx, 0., 0., 0., 0., wz]))))
            wait_until(lambda: len(records) >= seq)
        assert records == [(SOURCE, 0., 0., 0.), (SOURCE, .2, 0., -.2),
                           (SOURCE, 0., 0., -.2), (SOURCE, 0., 0., 0.)]
        # A new Core frame, then four real DDS publications from the vendor clock
        # without any further Core command. The original absolute expiry survives.
        time.sleep(.06)
        now = int(time.time() * 1000)
        pub.publish(String(data=json.dumps(dict(schema="motus.control/1", mode="twist", dof=6,
                                                stamp_ms=now, obs_stamp_ms=now, ttl_ms=300,
                                                source="mcp__actucore__navi", seq=5,
                                                values=[.2, 0., 0., 0., 0., 0.]))))
        wait_until(lambda: len(records) >= 5)
        assert call("info")["vendor"]["published_command"]["seq"] == 5
        expiry = engine.expires
        for _ in range(4):
            time.sleep(engine.poll_timeout(.02))
            engine.tick()
        wait_until(lambda: len(records) >= 9)
        assert records[4:] == [(SOURCE, .2, 0., 0.)] * 5 and expiry == engine.expires
        result = call("stop")
        assert result["state"] == "stopping" and result["dry_run"] and result["live_session_reserved"]
        assert not result["vendor"]["stop_fault"] and state.input_source.name == ""
        wait_until(lambda: len(records) >= 10)
        assert records[-1] == (SOURCE, 0., 0., 0.) and writes == ["ADD", "DELETE"]
        # Exercise an ambiguous ADD with the concrete generated service type.
        # A separate test lease starts without a source or any motor command.
        unknown_add = True
        probe = ServoMotion(controller, engine.io)
        stamp = robot.get_clock().now().to_msg()
        odom.header.stamp = state.header.stamp = battery.header.stamp = stamp
        controller.observe(state)
        probe.observe_battery(battery)
        probe.observe_odom(odom)
        assert probe.handle("probe", "open", {}, time.monotonic() + 1)["ok"]
        payload = {"values": (.2, 0., 0., 0., 0., 0.), "expires": time.monotonic() + .3}
        denied = probe.handle("probe", "frame", payload, time.monotonic() + 1)
        assert not denied["ok"] and "UNKNOWN(0)" in denied["stop_fault"] and SOURCE in denied["stop_fault"]
        assert not probe.handle("probe", "close", {}, time.monotonic() + 1)["ok"]
        assert writes == ["ADD", "DELETE", "ADD"] and len(records) == 10
    finally:
        bundle.stop_all()
        controller.close()
        robot.destroy_node()
        navi.destroy_node()
        ros.shutdown()
        rclpy.shutdown()
