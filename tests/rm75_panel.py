"""Development UI for the simulated RM75. Binds 127.0.0.1 only and is never part of a deployed image."""
import json
import threading
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from hardware import JOINT_LIMITS_DEG
from trajectory import check_joints


def start_panel(robot, teach, driver_dir):
    model = ET.parse(driver_dir / "resource/rm75_6f_v.urdf")
    lengths = [float(j.find("origin").get("xyz").split()[2]) for j in model.findall("joint")]
    page = Path(__file__).with_name("rm75_panel.html")
    address = "127.0.0.1:15719"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, payload, status=200):
            html = isinstance(payload, bytes)
            data = payload if html else json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "text/html; charset=utf-8" if html else "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.headers.get("Host") != address:
                return self.send_error(403)
            if self.path == "/":
                return self.reply(page.read_bytes())
            if self.path == "/model":
                return self.reply(dict(lengths=lengths, limits=JOINT_LIMITS_DEG))
            if self.path == "/list":
                return self.reply(teach.store.list_trajectories())
            if self.path == "/state":
                info = teach.dispatch("info", {})
                with robot.lock:
                    robot._advance()
                    info["angles"] = list(robot.joints)
                return self.reply(info)
            self.send_error(404)

        def do_POST(self):
            if (self.headers.get("Host") != address or self.headers.get("Origin") != "http://" + address
                    or self.headers.get_content_type() != "application/json" or self.path != "/action"):
                return self.send_error(403)
            try:
                size = int(self.headers["Content-Length"])
                if not 0 < size <= 4096:
                    raise ValueError("Invalid request size")
                args = json.loads(self.rfile.read(size))
                action = args.pop("action")
                if action == "drag":
                    angles = check_joints(args["angles"])
                    with robot.lock:
                        if not robot.in_drag or robot.auto_drag_motion:
                            raise ValueError("请先开始录制")
                    robot.set_drag_target(angles)
                    return self.reply({"ok": True})
                if action not in {
                    "start_trajectory",
                    "stop_trajectory",
                    "delete_trajectory",
                    "play",
                    "stop_motion",
                    "pause",
                    "resume",
                }:
                    raise ValueError("Unknown action")
                if action != "stop_motion":
                    args["confirm_motion"] = True
                self.reply(teach.dispatch(action, args))
            except (ValueError, TypeError, KeyError, RuntimeError, OSError) as exc:
                self.reply({"error": str(exc)}, 400)

    server = ThreadingHTTPServer(("127.0.0.1", 15719), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
