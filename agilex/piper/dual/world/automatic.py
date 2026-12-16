"""Sequential calibration over the existing two loopback Arm control services."""

import http.client
import json
import math
import time

import cv2
import numpy as np

from agilex.piper.monitor import MAX_FEEDBACK_AGE
from agilex.piper.user_motion import vector

from . import geometry as geo
from .session import observe, separation
from .streams import decode

BOARD_MM = 200.0
COUNTDOWN = 5
MAX_MM = 30.0
MAX_DEG = 3.0
START_TOLERANCE = 1.0
FINDING = {s: f"Finding board: {s} wrist" for s in geo.ARMS}


class StopUnconfirmed(RuntimeError):
    pass


def arm_call(port, action, **kwargs):
    request = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "tools/call",
        "params": {"name": "arm_control", "arguments": dict(action=action, **kwargs)},
    }
    client = http.client.HTTPConnection("127.0.0.1", port, timeout=1.5)
    try:
        client.request(
            "POST", "/mcp", json.dumps(request, allow_nan=False), {"Content-Type": "application/json"}
        )
        reply = json.load(client.getresponse())
    finally:
        client.close()
    if "error" in reply:
        raise RuntimeError(reply["error"]["message"])
    result = reply["result"]
    text = result["content"][0]["text"]
    if result.get("isError"):
        raise RuntimeError(text)
    return json.loads(text)


def validate(candidate):
    for side in geo.ARMS:
        rows = candidate["holdout"][side]
        if len(rows) != geo.HOLDOUT:
            raise ValueError(f"{side}: missing validation poses")
        for index, row in enumerate(rows, 1):
            if not (0 <= row["mm"] <= MAX_MM and 0 <= row["deg"] <= MAX_DEG):
                raise ValueError(
                    f"{side} validation {index}: {row['mm']:.1f} mm, {row['deg']:.2f}° exceeds limits"
                )


def near(actual, expected):
    return np.max(np.abs(np.asarray(actual) - expected)) <= START_TOLERANCE


class Sequence:
    def __init__(self, station, session, streams, cancel, report, profile):
        if station.get("accepted") is not True or station.get("sources") != streams.topics:
            raise ValueError("Station route needs on-site acceptance for these camera and joint topics.")
        self.session, self.streams = session, streams
        self.profile = profile
        self.cancel, self.report = cancel, report
        self.deadline = time.monotonic() + 1200
        self.arms = station["arms"]
        self.reference = np.array(station["front_corners_px"], dtype=float)
        if self.reference.shape != (4, 2) or not np.isfinite(self.reference).all():
            raise ValueError("Four reference board corners are required.")
        if (
            len({a["port"] for a in self.arms.values()}) != 2
            or len({a["serial"] for a in self.arms.values()}) != 2
        ):
            raise ValueError("Expected two different arm controllers.")
        self.paths = {}
        self.approach = {}
        self.locked_wrist = None
        for s in geo.ARMS:
            rows = [vector(x, 6, "joints_deg") for x in self.arms[s]["joints_deg"]]
            if len(rows) < session.targets[s]:
                raise ValueError(f"{s}: commission a route with at least {session.targets[s]} poses")
            if session.mounts is None:
                train = [(geo.chain(np.deg2rad(q))[-1], None) for q in rows[: -geo.HOLDOUT]]
                if not geo.diverse_turns(train):
                    raise ValueError(f"{s}: commission a route with two different rotation axes")
            self.paths[s] = np.asarray(rows)
            search = self.arms[s].get("find_board_deg", [])
            approach = [vector(q, 6, "find_board_deg") for q in search]
            self.approach[s] = np.asarray([*approach, rows[0]])
            if approach and np.max(np.abs(np.diff(self.approach[s], axis=0))) > 1.25:
                raise ValueError(f"{s}: board search requires verified small steps to the sampling start")
        self.expected = {s: self.paths[s][0] for s in geo.ARMS}

    def select_start(self):
        """The two poses are commissioned as a pair, including the stationary arm."""
        if all(len(path) == 1 for path in self.approach.values()):
            return False
        histories, _ = self.streams.snapshot(time.time())
        if not all(histories.get(s) for s in geo.ARMS):
            raise RuntimeError("Waiting for both Joints streams.")
        measured = {s: np.degrees(histories[s][-1][1]) for s in geo.ARMS}
        if all(near(measured[s], self.expected[s]) for s in geo.ARMS):
            return False
        entry = {s: self.approach[s][0] for s in geo.ARMS}
        if not all(near(measured[s], entry[s]) for s in geo.ARMS):
            raise RuntimeError("Place both arms at the verified search or sampling start.")
        if self.session.mounts is None or not self.profile:
            raise RuntimeError("Board search needs calibrated wrist mounts. Use the sampling start.")
        self.expected = entry
        return True

    def check(self):
        if self.cancel.is_set():
            raise RuntimeError("Calibration cancelled")
        if time.monotonic() >= self.deadline:
            raise RuntimeError("Calibration timed out")

    def status(self, side, moving=False):
        self.check()
        device = self.arms[side]
        response = arm_call(device["port"], "get_status")
        state = response["snapshot"]
        faults = state["faults"]
        if (
            not device["serial"]
            or state["capabilities"]["point_to_point"]["device_serial"] != device["serial"]
        ):
            raise RuntimeError(f"{side}: controller binding changed")
        if not state["connected"] or not state["fresh"]:
            raise RuntimeError(f"{side}: waiting for fresh joint feedback")
        if not state["motion_enabled"]:
            raise RuntimeError(f"{side}: station motion permission is off. Contact the station operator.")
        if not state["control_mode"].startswith("CAN_CTRL") or state["enabled"] != [True] * 6:
            raise RuntimeError(f"{side}: controller is not ready in CAN mode")
        if not faults["arm_status"].startswith("NORMAL") or faults["error_code"] or faults["motor_faults"]:
            raise RuntimeError(f"{side}: controller fault")
        grip = state["gripper"]
        if not grip or grip["error_code"] or not math.isfinite(grip["width_mm"]) or grip["width_mm"] < 0:
            raise RuntimeError(f"{side}: check gripper feedback")
        if "empty_gripper_mm" in device:
            # A measured opening belongs to this route. Never command the fingers.
            width = vector([device["empty_gripper_mm"]], 1, "empty_gripper_mm")[0]
            if width < 0 or abs(grip["width_mm"] - width) > 0.5:
                raise RuntimeError(f"{side}: restore the verified empty gripper opening")
        elif grip["width_mm"] > 2:
            raise RuntimeError(f"{side}: verify the closed, empty gripper")
        limits = np.array(state["joint_limits_deg"])
        positions = np.vstack(
            (self.approach[side], self.paths[side], vector(state["joints_deg"], 6, "joints_deg"))
        )
        if limits.shape != (6, 2) or not np.all((limits[:, 0] <= positions) & (positions <= limits[:, 1])):
            raise RuntimeError(f"{side}: current pose or route exceeds joint limits")
        if not moving and (state["busy"] or not near(positions[-1], self.expected[side])):
            raise RuntimeError(f"{side}: expected an idle arm at the verified waypoint")
        return response

    def feedback(self, moving=None):
        self.check()
        now = time.time()
        joints, images = self.streams.snapshot(now)
        if any(v not in images for v in geo.VIEWS):
            raise RuntimeError("A camera stream is stale")
        for s, history in joints.items():
            if not history or now - history[-1][0] > MAX_FEEDBACK_AGE:
                raise RuntimeError(f"{s}: stale joint feedback")
            if s != moving and not near(np.degrees(history[-1][1]), self.expected[s]):
                raise RuntimeError(f"{s}: joint feedback differs from the verified waypoint")
        return joints, images

    def placement(self, pixels):
        corners = pixels[[0, 8, 53, 45]]
        if np.max(np.linalg.norm(self.reference - corners, axis=1)) <= 20:
            return ""
        x, y = (self.reference - corners).mean(axis=0)
        if max(abs(x), abs(y)) < 5:
            return "Check board orientation and printed size."
        direction = ("right" if x > 0 else "left") if abs(x) > abs(y) else ("down" if y > 0 else "up")
        return f"Move the board {direction} in the front view."

    def countdown(self, searching):
        self.report("Place the board", "", "Lay the board flat between the arms, then step clear.")
        expires = time.monotonic() + 120
        previous = anchor = None
        tracked = ["front"] if searching else geo.VIEWS
        started = 0.0
        while True:
            for side in geo.ARMS:
                self.status(side)
            _, images = self.feedback()
            views = observe(images, geo.VIEWS)
            self.check()
            now = time.monotonic()
            if now > expires:
                raise RuntimeError("Board setup timed out. Check placement and run Auto Calibrate again.")
            missing = [v for v in geo.VIEWS if not views.get(v) or (v in tracked and views[v][2] is None)]
            if any(views[v][1] != self.session.sizes[v] for v in geo.VIEWS if views.get(v)):
                raise RuntimeError("Camera resolution changed. Repeat camera setup.")
            hint = (
                "Show the full board to: " + ", ".join(missing)
                if missing
                else self.placement(views["front"][2])
            )
            if anchor is not None:
                if hint or any(separation(anchor[v][2], views[v][2]) > 3 for v in tracked):
                    raise RuntimeError("Countdown cancelled. Check the board and start again.")
                if any(views[v][0] <= previous[v][0] for v in geo.VIEWS):
                    raise RuntimeError("Countdown cancelled. Check camera timestamps.")
                remaining = math.ceil(started + COUNTDOWN - now)
                if remaining <= 0:
                    self.session.anchor = anchor["front"][2]
                    return
            elif hint:
                self.report("Place the board", "", hint)
            elif previous is not None and all(
                views[v][0] > previous[v][0]
                and (v not in tracked or separation(previous[v][2], views[v][2]) <= 1.5)
                for v in geo.VIEWS
            ):
                started, anchor, remaining = now, views, COUNTDOWN
                tracked = [v for v in geo.VIEWS if views[v][2] is not None]
            else:
                self.report("Keep the board still", "", "Keep the board flat and leave the workspace.")
            if anchor is not None:
                self.report(
                    "Motion countdown", f"{remaining} s", "Step clear. Stop Calibration cancels motion."
                )
            previous = None if hint else views
            self.cancel.wait(0.25)

    def front(self, detection):
        if detection is None or detection[2] is None:
            raise RuntimeError("Show the entire checkerboard in the front camera")
        _, size, pixels = detection
        if size != self.session.sizes["front"]:
            raise RuntimeError("Front camera resolution changed")
        if separation(self.session.anchor, pixels) > 3:
            raise RuntimeError("Board moved during calibration")

    def check_view(self, images):
        names = ["front"]
        if self.locked_wrist:
            names.append(self.locked_wrist)
        views = observe(images, names)
        self.front(views["front"])
        if self.locked_wrist:
            wrist = views[self.locked_wrist]
            if not wrist or wrist[2] is None or wrist[1] != self.session.sizes[self.locked_wrist]:
                raise RuntimeError("Right wrist lost the board during left arm search.")

    def find_board(self, side):
        """Follow the commissioned approach. Never extrapolate a missed observation."""
        path = self.approach[side]
        for i, target in enumerate(path[1:], 1):
            joints, images = self.feedback()
            self.check_view(images)
            gray = decode(images[side][1])
            if gray.shape[::-1] != self.session.sizes[side]:
                raise RuntimeError(f"{side}: camera resolution changed")
            expected = geo.wrist_projection(
                self.profile, side, joints[side][-1][1], self.session.anchor, self.session.width
            )
            hint = "Approaching the board. Keep clear."
            if len(expected) >= 6:
                corners = cv2.goodFeaturesToTrack(gray, 170, 0.04, 9, blockSize=5)
                if corners is None:
                    raise RuntimeError(f"{side}: no board features in the expected view")
                distances = np.linalg.norm(expected[:, None, :] - corners[:, 0], axis=2)
                matches = int((distances.min(axis=1) < 12).sum())
                if matches < max(4, len(expected) // 3):
                    raise RuntimeError(f"{side}: board search lost the expected corners")
                hint = f"{matches} of {len(expected)} expected corners nearby. Keep clear."
            self.report(FINDING[side], f"{i} / {len(path) - 1}", hint)
            self.move(side, target)
            # Use an image taken after arrival, including on fast acknowledgements.
            arrived = time.time()
            while images[side][0] <= arrived or joints[side][-1][0] <= arrived:
                self.cancel.wait(0.05)
                joints, images = self.feedback()
        self.report(f"Checking {side} wrist", "", "Keep clear. Checking all 54 corners.")

    def sample(self, side):
        views = ["front", side]
        self.session.previous.clear()
        deadline = time.monotonic() + 6
        message = "Waiting for a stable image"
        while time.monotonic() < deadline:
            joints, images = self.feedback()
            detections = observe(images, views)
            self.front(detections["front"])
            try:
                front_stamp, pixels = self.session._stable("front", detections["front"])
                stamp, wrist = self.session._stable(side, detections[side])
                self.session._arm(side, joints[side], stamp, front_stamp, wrist, pixels, self.expected[side])
                return
            except ValueError as exc:
                message = str(exc)
            self.cancel.wait(0.15)
        raise RuntimeError(f"{side}: {message}")

    def move(self, side, target):
        other = "right" if side == "left" else "left"
        self.status(other)
        self.status(side)
        _, images = self.feedback()
        self.check_view(images)
        port = self.arms[side]["port"]
        self.check()
        try:
            response = arm_call(
                port, "set_joints", joints_deg=target.tolist(), joint_mode="absolute", speed_percent=1
            )
            if response["state"] == "running":
                task_id = response["action_id"]
                deadline = time.monotonic() + 65
                while True:
                    self.cancel.wait(0.1)
                    self.check()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"{side}: waypoint timed out")
                    _, images = self.feedback(moving=side)
                    self.check_view(images)
                    self.status(other)
                    status = self.status(side, moving=True)
                    task = status["task"]
                    if task.get("task_id") != task_id or task["state"] in ("failed", "cancelled"):
                        raise RuntimeError(f"{side}: waypoint failed or interrupted")
                    if task["state"] == "completed" and not status["snapshot"]["busy"]:
                        break
            elif response["state"] != "completed":
                raise RuntimeError(f"{side}: waypoint not accepted")
            self.expected[side] = target
            self.status(side)
            self.status(other)
        except Exception:
            try:
                stopped = arm_call(port, "stop_motion")
            except Exception as exc:
                raise StopUnconfirmed(f"{side}: STOP unconfirmed. Check the controller.") from exc
            if not stopped.get("controller_idle_confirmed"):
                raise StopUnconfirmed(f"{side}: STOP requested. Verify standstill on site.")
            raise

    def run(self):
        searching = self.select_start()
        self.countdown(searching)
        self.report("Checking calibration board", "")
        for side in ("right", "left"):
            if searching:
                self.find_board(side)
            self.sample(side)
            if searching and side == "right":
                self.locked_wrist = side
        self.locked_wrist = None
        for side in geo.ARMS:
            route = self.paths[side]
            for index, target in enumerate(route[1:], 2):
                self.report(f"Calibrating {side} arm", f"{index} / {len(route)}")
                self.move(side, target)
                self.sample(side)
            self.report(f"Returning {side} arm", "")
            for target in route[-2::-1]:
                self.move(side, target)
        self.report("Validating calibration", "")
        self.session.solve()
        validate(self.session.candidate)
        for side in geo.ARMS:
            self.status(side)
        _, images = self.feedback()
        self.front(observe(images, ["front"])["front"])
        self.check()
        return self.session.candidate
