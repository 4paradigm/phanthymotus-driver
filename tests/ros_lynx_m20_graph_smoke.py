"""Offline Humble integration for the two Pro graph checks, using an actual Core bridge.

Source ROS Humble and the driver's drdds overlay first. Pass a local, reviewed
ros2_bridge.py from PhanthyMotus Core with --core-bridge. No robot is required.
The fixture runs two loopback DDS domains and a random loopback HTTP MCP port.
"""
import argparse
import asyncio
from collections import defaultdict
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import queue
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from http.server import ThreadingHTTPServer


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
IDS = ("graph_sdk_contract", "graph_topic_changes")
NS = "selected_graph_fixture"
SOURCE = "/" + NS + "/lynx_m20/ros_graph"
IMU = "/selected_graph/imu"
DRIVER_IMU = "/selected_graph/driver_subscription"
EXTRA = "/selected_graph/lifecycle_probe"
CORE_BLOB = "affe40e1f46182bb28af14b3a4b6846feb40ef75"


def send(channel, obj):
    channel.sendall(json.dumps(obj, separators=(",", ":")).encode() + b"\n")


def worker(role, fd, domain, core_path, expected_blob):
    """A separate DDS participant, in an independent process and context."""
    domain = int(domain)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    ch = socket.socket(fileno=int(fd))
    if role == "robot":
        import rclpy
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        rclpy.init(args=[])
        node = rclpy.create_node("selected_robot_graph_fixture")
        pubs = {}
        try:
            send(ch, {"ready": True})
            for line in ch.makefile("rb"):
                op, topic, kind = json.loads(line)
                if op == "stop":
                    break
                if op == "add":
                    assert topic not in pubs
                    pubs[topic] = node.create_publisher({"imu": Imu, "text": String}[kind], topic, 5)
                elif op == "drop":
                    assert node.destroy_publisher(pubs.pop(topic))
                else:
                    raise ValueError("unknown graph mutation")
                send(ch, {"mutation": [op, topic, kind]})
        finally:
            node.destroy_node()
            rclpy.shutdown()
            ch.close()
        return

    content = Path(core_path).read_bytes()
    actual = hashlib.sha1(b"blob " + str(len(content)).encode() + b"\0" + content).hexdigest()
    if actual != expected_blob:
        raise ValueError("Core source does not match expected Git blob")
    spec = importlib.util.spec_from_file_location("actual_selected_core", core_path)
    core = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(core)
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever)
    thread.start()
    try:
        core.start(loop)
        assert core._running and core._node_main.context.get_domain_id() == domain
        for name in ("ros_graph", *IDS):
            topic = SOURCE if name == "ros_graph" else SOURCE + "/" + name

            async def receive(data, fmt, key=name, out=topic):
                send(ch, {"name": key, "topic": out, "format": fmt,
                          "result": json.loads(data), "core_last_seen": core.get_last_seen(out)})

            core.subscribe(name, topic, "data/json", loop, receive)
        send(ch, {"ready": True, "core_blob": actual})
        assert json.loads(ch.makefile("rb").readline())[0] == "stop"
    finally:
        core.stop()
        if core._thread:
            core._thread.join(3)
            assert not core._thread.is_alive()
        loop.call_soon_threadsafe(loop.stop)
        thread.join(3)
        assert not thread.is_alive()
        loop.close()
        ch.close()


class Peer:
    def __init__(self, role, domain, args):
        self.ch, other = socket.socketpair()
        self.events = queue.Queue()
        self.log = defaultdict(list)
        self.pid = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), "--worker", role,
             str(other.fileno()), str(domain), str(args.core_bridge), args.core_blob],
            pass_fds=(other.fileno(),))
        other.close()
        def read():
            try:
                for line in self.ch.makefile("rb"):
                    self.events.put(json.loads(line))
            finally:
                self.events.put({"closed": True})
        self.reader = threading.Thread(target=read, daemon=True)
        self.reader.start()
        try:
            self.wait(lambda msg: msg.get("ready"), "worker startup")
        except BaseException:
            self.close()
            raise

    def wait(self, predicate, why, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                msg = self.events.get(timeout=max(.001, deadline-time.monotonic()))
            except queue.Empty:
                break
            if msg.get("closed"):
                raise RuntimeError("DDS worker closed during " + why)
            if "name" in msg:
                self.log[msg["name"]].append(msg)
            if predicate(msg):
                return msg
        raise AssertionError("timed out waiting for " + why)

    def mutate(self, op, topic, kind="text"):
        command = [op, topic, kind]
        send(self.ch, command)
        self.wait(lambda m: m.get("mutation") == command, str(command))

    def collect_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                msg = self.events.get(timeout=max(.001, deadline-time.monotonic()))
            except queue.Empty:
                break
            if msg.get("closed"):
                raise RuntimeError("DDS worker closed during stop barrier")
            if "name" in msg:
                self.log[msg["name"]].append(msg)

    def close(self):
        if self.pid.poll() is None:
            try:
                send(self.ch, ["stop", "", ""])
            except OSError:
                pass
        try:
            code = self.pid.wait(timeout=12)
        except subprocess.TimeoutExpired:
            self.pid.kill()
            self.pid.wait()
            raise
        finally:
            self.ch.close()
            self.reader.join(3)
        assert code == 0 and not self.reader.is_alive(), ("DDS child shutdown", code)


def setup_loopback(path):
    # No shared memory transport or physical interface is allowed by this profile.
    path.write_text('''<?xml version="1.0" encoding="utf-8"?>
<dds xmlns="http://www.eprosima.com"><profiles><transport_descriptors><transport_descriptor>
<transport_id>selected_loopback</transport_id><type>UDPv4</type>
<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
</transport_descriptor></transport_descriptors>
<participant profile_name="selected_graph" is_default_profile="true"><rtps>
<defaultUnicastLocatorList><locator><udpv4><address>127.0.0.1</address></udpv4></locator></defaultUnicastLocatorList>
<builtin><metatrafficUnicastLocatorList><locator><udpv4><address>127.0.0.1</address></udpv4></locator></metatrafficUnicastLocatorList>
<metatrafficMulticastLocatorList><locator><udpv4><address>239.255.0.1</address></udpv4></locator></metatrafficMulticastLocatorList></builtin>
<userTransports><transport_id>selected_loopback</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports>
</rtps></participant></profiles></dds>''', encoding="utf-8")
    os.environ.update(ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(path), FASTDDS_DEFAULT_PROFILES_FILE=str(path))


def verify(args):
    import yaml
    sys.path[:0] = [str(ROOT), str(DRIVER)]
    from common.vendor_runtime import DriverBundle, DualDomainROS2, make_handler
    from device import build_plugins
    cfg = yaml.safe_load((DRIVER / "config.yaml").read_text())
    cfg.update(model_variant="pro", ros_namespace=NS)
    cfg["ros"].update(robot_domain_id=args.robot_domain, core_domain_id=args.core_domain, robot_interface="lo")
    cfg["basic_server"].update(enabled=False, host="127.0.0.1")
    cfg["topics"]["imu"] = IMU
    # The production driver itself subscribes to all four configured sensor topics.
    # Scope a normal ROS remap to just its robot node, leaving IMU available for
    # genuine absent/wrong-only/right-only tests. Other participants are unmodified.
    original_args = sys.argv
    try:
        sys.argv = [sys.argv[0], "--ros-args", "-r", f"lynx_m20_driver_robot:{IMU}:={DRIVER_IMU}"]
        ros = DualDomainROS2(args.robot_domain, args.core_domain)
    finally:
        sys.argv = original_args
    ros.start_spin()
    plugins = []
    core = robot = server = http_thread = None
    result = {"robot_domain": args.robot_domain, "core_domain": args.core_domain, "core_blob": args.core_blob,
              "native_interface_enabled": False, "hardware_tested": False, "actuator_rpc_count": 0,
              "input": "real robot-domain graph discovery of synthetic loopback endpoints", "observations": {}}
    try:
        plugins = build_plugins(cfg, NS, ros)
        bundle = DriverBundle(plugins)
        bundle.start_all()
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(lambda: bundle, "graph-smoke", "local"))
        http_thread = threading.Thread(target=server.serve_forever)
        http_thread.start()
        def rpc(method, params):
            body = json.dumps({"jsonrpc":"2.0","id":1,"method":method,"params":params}).encode()
            req = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/mcp",
                                         data=body, headers={"Content-Type":"application/json"})
            with urllib.request.urlopen(req, timeout=6) as response:
                reply = json.load(response)
            assert "error" not in reply, reply
            return reply["result"]
        def call(name, action=None, **opts):
            assert name in ("ros_graph", *IDS)
            if action is not None:
                opts["action"] = action
            return json.loads(rpc("tools/call", {"name": name, "arguments": opts})["content"][0]["text"])
        catalog = {d["name"]:d for d in rpc("tools/list", {})["tools"]}
        assert all(catalog[k]["type"] == "processor" for k in IDS)
        assert catalog["ros_graph"]["topic_out"][0]["topic"] == SOURCE
        snapshot = call("ros_graph")
        assert "topics" in snapshot and "nodes" in snapshot, snapshot
        core = Peer("core", args.core_domain, args)
        robot = Peer("robot", args.robot_domain, args)
        for key in IDS:
            info = call(key, "info", input_topic=SOURCE)
            assert info["topic_out"][0]["topic"] == SOURCE+"/"+key, info
            call(key, "start", input_topic=SOURCE)
        call("ros_graph", "start")
        def observe(label, source_test, checks_test, change_test=None):
            flags = {}
            def collect(msg):
                k = msg.get("name")
                if not k or k in flags:
                    return False
                value = msg["result"]
                # Processors may wrap tool metadata around the calculated result.
                val = value.get("result", value)
                ok = (k=="ros_graph" and source_test(dict(val["topics"])) or
                      k==IDS[0] and checks_test(val["checks"]) or
                      k==IDS[1] and (change_test is None or change_test(val)))
                if ok:
                    assert msg["format"]=="data/json" and msg["core_last_seen"]>0
                    flags[k] = ({"topics":{name:val_topic for name,val_topic in val["topics"]
                                           if name in (IMU,DRIVER_IMU,EXTRA,*[cfg["topics"][a] for a in ("gps","joints","odometry")])}}
                                if k=="ros_graph" else val)
                return len(flags)==3
            core.wait(collect, label)
            result["observations"][label] = flags
        def absent(t):
            return IMU not in t and t.get(DRIVER_IMU)==["sensor_msgs/msg/Imu"]
        def states(imu_status):
            return lambda c:c.get(IMU)==imu_status and all(c.get(cfg["topics"][k])=="match" for k in ("gps","joints","odometry"))
        observe("initial", absent, states("absent"), lambda v:v["baseline_only"] is True)
        robot.mutate("add", IMU)
        observe("wrong_type_appeared", lambda t:t.get(IMU)==["std_msgs/msg/String"], states("type_mismatch"),
                lambda v:IMU in v["added"])
        robot.mutate("drop", IMU)
        observe("wrong_type_removed", absent, states("absent"), lambda v:IMU in v["removed"])
        robot.mutate("add", IMU, "imu")
        observe("correct_type_appeared", lambda t:t.get(IMU)==["sensor_msgs/msg/Imu"], states("match"),
                lambda v:IMU in v["added"])
        robot.mutate("drop", IMU)
        observe("correct_type_removed", absent, states("absent"), lambda v:IMU in v["removed"])
        for k in IDS:
            call(k, "stop")
        # Drain possible pre-stop deliveries using two actual source frames. Then
        # mutate the robot graph once more; the source must continue visibly running.
        for i in range(2):
            core.wait(lambda m:m.get("name")=="ros_graph", "drain source "+str(i))
        counts = {k:len(core.log[k]) for k in IDS}
        robot.mutate("add", EXTRA)
        for i in range(3):
            core.wait(lambda m:m.get("name")=="ros_graph" and EXTRA in dict(m["result"]["topics"]),
                      "positive post-stop source witness "+str(i))
        assert counts=={k:len(core.log[k]) for k in IDS}, "a stopped processor still published"
        result["post_stop"] = {"counts_at_barrier":counts, "counts_after_three_live_source_frames":
                               {k:len(core.log[k]) for k in IDS}, "added_source_topic":EXTRA}
        call("ros_graph","stop")
        core.collect_for(.25)
        source_at_barrier = len(core.log["ros_graph"])
        robot.mutate("drop", EXTRA)
        deadline = time.monotonic()+6
        while EXTRA in dict(call("ros_graph", "read")["topics"]):
            if time.monotonic() >= deadline:
                raise AssertionError("one-shot read did not see the post-stop graph mutation")
            time.sleep(.05)
        core.collect_for(2.25)  # source timer period is one second
        assert len(core.log["ros_graph"])==source_at_barrier, "stopped source still published"
        result["source_stop"] = {"source_frames_before":source_at_barrier, "source_frames_after":len(core.log["ros_graph"]),
                                 "observation_seconds":2.25, "one_shot_saw_removed_topic":EXTRA}
        for k in IDS:
            call(k, "start", input_topic=SOURCE)
        call("ros_graph","start")
        observe("restart_has_new_baseline", lambda t:absent(t) and EXTRA not in t, states("absent"),
                lambda v:v["baseline_only"] is True and v["added"]==[] and v["removed"]==[])
        for k in IDS:
            call(k,"stop")
        call("ros_graph","stop")
        result["source_snapshot_compatible"] = True
    finally:
        if server:
            server.shutdown(); server.server_close(); http_thread.join(4)
        if core:
            core.close()
        if robot:
            robot.close()
        for plugin in reversed(plugins):
            plugin.stop()
        ros.shutdown()
        for thread in ros._threads:
            thread.join(3)
            assert not thread.is_alive()
    result["passed"] = True
    return result


if __name__ == "__main__":
    if len(sys.argv)>1 and sys.argv[1]=="--worker":
        worker(*sys.argv[2:])
    else:
        ap=argparse.ArgumentParser(description=__doc__)
        ap.add_argument("--core-bridge", type=Path, required=True)
        ap.add_argument("--core-blob", default=CORE_BLOB, help="reviewed Core bridge Git blob id")
        ap.add_argument("--robot-domain", type=int, default=141)
        ap.add_argument("--core-domain", type=int, default=142)
        ap.add_argument("--output", type=Path)
        args=ap.parse_args()
        if args.robot_domain==args.core_domain or not all(0<=d<=230 for d in (args.robot_domain,args.core_domain)):
            ap.error("choose two distinct DDS domain IDs in 0..230")
        args.core_bridge=args.core_bridge.resolve(strict=True)
        with tempfile.TemporaryDirectory() as temp:
            setup_loopback(Path(temp)/"loopback.xml")
            receipt=verify(args)
        if args.output:
            args.output.write_text(json.dumps(receipt,indent=2)+"\n",encoding="utf-8")
        print("M20 Pro graph checks passed on local DDS domains",args.robot_domain,args.core_domain)
