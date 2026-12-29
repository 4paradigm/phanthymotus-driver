"""Isolated logic demo. No ROS initialization, real calibration or device connection."""
import argparse
import json
import os
import threading
import time
from urllib.request import Request, urlopen

from press_button import Frame, OPEN, PressButtonPlugin, Refused

# Synthetic values. Never load these into config.yaml or copy to hardware.
DEMO = {
    "commissioned": True,
    "approach_deg": [[0] * 7, [-3] + [0] * 6, [-6] + [0] * 6],
    "stroke_deg": [[x] + [0] * 6 for x in (-6.3, -6.6, -6.9)],
    "normal": [1, 0, 0], "unloaded_n": [0, 0, 0], "contact_n": 1, "limit_n": 2, "torque_nm": 1,
    "absolute_n": 5, "settle_deg": 0.05,
}


class Panel:
    def __init__(self, scenario="contact"):
        self.pose = tuple(DEMO["approach_deg"][0])
        self.shape = OPEN
        self.scenario = scenario
        self.events = []
        self.seq = 0

    def start(self, cancel):
        pass

    def read(self):
        self.seq += 1
        force = 0.0
        if self.pose[0] <= -6.6:
            if self.scenario == "stale":
                raise Refused("stale_force", "模拟腕力断流")
            force = {"contact": 1.2, "overload": 2.5, "miss": 0.0}[self.scenario]
        return Frame(self.pose, 0, self.shape, (force, 0., 0.), (0.,) * 3,
                     self.seq, self.seq, self.seq)

    def arm(self, pose):
        self.events.append(("arm", pose[0]))
        self.pose = pose

    def hand(self, shape):
        self.events.append(("hand", "open" if shape == OPEN else "point"))
        self.shape = shape

    def hold(self):
        self.events.append(("hold", self.pose[0]))
        return True

    def close(self):
        pass


def demo_card(panel, notify):
    return PressButtonPlugin({"allow_motion": True, "targets": {"demo_panel": DEMO}},
                             lambda p: panel, notify=notify, simulated=True)


def serve():
    # Use the actual bundle HTTP handler, without running main() or starting ROS.
    import main
    from http.server import ThreadingHTTPServer

    core = "http://127.0.0.1:15678"
    os.environ["AGENT_CORE_URL"] = core

    def notify(uid, status, result, tool):
        data = dict(action_id=uid, status=status, result=result, tool=tool, ts=time.time())
        try:
            with urlopen(Request(core + "/api/acp/complete", json.dumps(data).encode(),
                                 {"Content-Type": "application/json"}), timeout=3):
                pass
        except OSError:
            print("本地 ACP 回调失败，请用 info 查看模拟结果", flush=True)

    name = "Tianyi Press Demo (offline)"
    bundle = main.TianyiDeviceBundle({"name": name, "plugins": {}}, "press_demo", None, None)
    bundle._plugins.append(demo_card(Panel(), notify))
    bundle.start_all()
    main._bundle = bundle
    with ThreadingHTTPServer(("127.0.0.1", 15789), main.make_handler()) as server:
        main._start_registration(server.server_port, name, "driver")
        try:
            server.serve_forever()
        finally:
            bundle.stop_all()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--serve", action="store_true", help="仅本机画布模拟，需要驱动导入环境")
    parser.add_argument("--scenario", choices=["contact", "miss", "overload", "stale"], default="contact")
    args = parser.parse_args()
    if args.serve:
        serve()
    else:
        done = threading.Event()
        panel = Panel(args.scenario)
        card = demo_card(panel, lambda *args: done.set())
        card.dispatch("press", {"target": "demo_panel", "confirm_motion": True})
        if not done.wait(5):
            raise SystemExit("simulation timed out")
        print(json.dumps({"events": panel.events, "result": card.last}, ensure_ascii=False, indent=2))
