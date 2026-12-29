"""Synchronous pick and place by normalized image position or horizontal displacement."""

import math

import numpy as np

from .geometry import load_targets
from .gripper import Gripper
from .motion import FeedbackPending, pose_close, rotation, vector


class Transfer:
    def __init__(self, client, motion, observation, config, selected, send, stage, displacement_mm=None,
                 rotation_deg=0, *, return_to_pick=False):
        self.client, self.motion, self.config = client, motion, config
        self.send, self.stage = send, stage
        self.displacement_mm = displacement_mm
        self.metadata, self.pixels, self.targets = load_targets(
            observation, config, client.status()["endpoint"], selected, displacement_mm)
        self.reference = vector(self.metadata["pose"], 6, "observation pose")
        self.grip_orientation = self.reference[3:]
        self.rotation_deg = rotation_deg
        self.rotation_path = None
        self.rotation_completed = False
        self.frames = self.metadata["frames"]
        work = vector(self.frames["work"]["pose"], 6, "work frame")
        self.work_rotation, self.work_translation = rotation(work), np.asarray(work[:3])
        self.reference_z = self.base(self.reference)[2]
        self.path_guard = self.plane_guard
        self.gripper = Gripper(client, motion, self._send, self.check)
        self.current_stage = "checking"
        self.last_completed_stage = None
        self.holding_object_possible = False
        self.release_completed = False
        self.return_to_pick = return_to_pick
        self.pick_pose = self.release_pose = None

    def set_stage(self, name):
        if name != "checking":
            self.last_completed_stage = self.current_stage
        self.current_stage = name
        self.stage(name)

    def progress(self):
        return {"stage": self.current_stage, "last_completed_stage": self.last_completed_stage,
                "holding_object_possible": self.holding_object_possible,
                "release_completed": self.release_completed,
                "rotation_deg": self.rotation_deg, "rotation_completed": self.rotation_completed,
                "feedback_recoveries": self.motion.feedback_recoveries}

    @staticmethod
    def position_guard(error, tolerance, message):
        # Nominal reach tolerances are unchanged. A <=2 mm transient may settle
        # naturally; no next command is sent until it is back inside tolerance.
        if error > max(0.002, tolerance) + 1e-9:
            raise RuntimeError(message)
        if error > tolerance:
            raise FeedbackPending(message)

    def base(self, pose):
        return self.work_rotation @ np.asarray(pose[:3]) + self.work_translation

    def pose(self, base_position):
        position = self.work_rotation.T @ (np.asarray(base_position) - self.work_translation)
        return [*position.tolist(), *self.grip_orientation]

    def orientation_guard(self, pose):
        direction = (self.work_rotation @ rotation(pose))[2, 2]
        if -direction < math.cos(math.radians(1)):
            raise RuntimeError("Transfer requires the installed gripper to point vertically down")
        if self.rotation_path is None:
            expected = [*pose[:3], *self.grip_orientation]
            if not pose_close(pose, expected, distance=math.inf, angle=1):
                raise RuntimeError("Transfer orientation changed")
        else:
            start_rotation, requested = self.rotation_path
            relative = start_rotation.T @ rotation(pose)
            angle = math.degrees(math.atan2(relative[1, 0], relative[0, 0]))
            # The two representations of the half-turn describe the same endpoint.
            if abs(requested) == 180 and abs(angle + requested) <= 1:
                angle += math.copysign(360, requested)
            if not min(0, requested) - 1 <= angle <= max(0, requested) + 1:
                raise RuntimeError("Gripper rotation left the requested Rz interval")

    def plane_guard(self, feedback):
        self.position_guard(abs(self.base(feedback["pose"])[2] - self.reference_z), 0.001,
                            "Arm left the observation height; run observe again")

    def guard(self, feedback):
        if self.motion.frames() != self.frames:
            raise RuntimeError("Work or tool frame changed; run observe again")
        self.orientation_guard(feedback["pose"])
        self.path_guard(feedback)

    def check(self):
        def sample():
            feedback = self.motion.read()
            self.guard(feedback)
            return feedback
        return self.motion.retry_feedback(sample)

    def _send(self, method, *args):
        self.check()
        self.send(method, *args)

    def hold(self, pose):
        anchor = self.base(pose)
        def stationary(feedback):
            actual = self.base(feedback["pose"])
            self.position_guard(np.linalg.norm(actual[:2] - anchor[:2]), 0.001,
                                "Arm moved during gripper operation")
            self.position_guard(abs(actual[2] - anchor[2]), 0.001,
                                "Arm moved during gripper operation")
            if not feedback["idle"]:
                raise FeedbackPending("Arm moved during gripper operation")
        self.path_guard = stationary

    def move(self, target, *, vertical):
        start = self.check()["pose"]
        a, b = self.base(start), self.base(target)
        # Replay can have distinct measured and nominal XY. Until dispatch,
        # require the original stationary hold as well as the path envelope.
        replay = self.return_to_pick and self.current_stage in ("place_descend", "place_lift")
        def path(feedback, *, departing=False):
            actual = self.base(feedback["pose"])
            if vertical:
                xy_limit = 0.001 if feedback["idle"] and not departing else 0.002
                self.position_guard(np.linalg.norm(actual[:2] - b[:2]), xy_limit,
                                    "Vertical motion left its fixed XY column")
                self.position_guard(max(min(a[2], b[2]) - actual[2], actual[2] - max(a[2], b[2]), 0),
                                    0.001, "Vertical motion exceeded its height interval")
            else:
                self.position_guard(max(abs(actual[2] - a[2]), abs(actual[2] - self.reference_z)),
                                    0.001, "Horizontal motion changed height")

        def reached(feedback):
            actual = self.base(feedback["pose"])
            return np.linalg.norm(actual[:2] - b[:2]) <= 0.001 and abs(actual[2] - b[2]) <= 0.001

        if vertical and replay:
            stationary = self.path_guard

            def before_dispatch(feedback):
                stationary(feedback)
                path(feedback, departing=True)

            self.path_guard = before_dispatch
        else:
            self.path_guard = path
        self._send("rm_movel", target, self.config["speed_percent"], 0, 0, 0)
        self.path_guard = path
        self.motion.settled(guard=self.guard,
                            check=self.gripper.state, reached=reached)
        self.hold(target)
        self.check()
        return list(target)

    def horizontal(self, xy):
        current = self.check()["pose"]
        base = self.base(current)
        base[:2] = xy
        base[2] = self.reference_z
        return self.move(self.pose(base), vertical=False)

    def rotate(self, current):
        if not self.rotation_deg:
            return current
        self.check()
        self.set_stage("rotate_gripper")
        start_rotation = rotation([*current[:3], *self.grip_orientation])
        # Right multiplication rotates around the gripper's own Z, which points
        # down: a positive angle is clockwise when viewed from above.
        rz = rotation([0, 0, 0, 0, 0, math.radians(self.rotation_deg)])
        orientation = start_rotation @ rz
        cy = math.hypot(orientation[0, 0], orientation[1, 0])
        ry = math.atan2(-orientation[2, 0], cy)
        if cy > 1e-9:
            rx = math.atan2(orientation[2, 1], orientation[2, 2])
            yaw = math.atan2(orientation[1, 0], orientation[0, 0])
        else:
            rx, yaw = 0.0, math.atan2(-orientation[0, 1], orientation[1, 1])
        target = [*current[:3], rx, ry, yaw]
        anchor = self.base(current)

        def fixed_position(feedback):
            actual = self.base(feedback["pose"])
            self.position_guard(np.linalg.norm(actual[:2] - anchor[:2]), 0.001,
                                "Gripper rotation changed XY position")
            self.position_guard(abs(actual[2] - anchor[2]), 0.001,
                                "Gripper rotation changed height")

        self.rotation_path = (start_rotation, self.rotation_deg)
        self.path_guard = fixed_position
        self._send("rm_movel", target, self.config["speed_percent"], 0, 0, 0)
        self.motion.settled(guard=self.guard, check=self.gripper.state,
                            reached=lambda f: pose_close(f["pose"], target, distance=0.001, angle=1))
        self.grip_orientation = target[3:]
        self.rotation_path = None
        self.hold(target)
        self.check()
        self.rotation_completed = True
        return target

    def cycle(self, kind, current, *, on_pick_ready=None, leave_open=False):
        top = [*current[:3], *self.grip_orientation]
        if kind == "place" and self.return_to_pick:
            if self.pick_pose is None:
                raise RuntimeError("Missing grasp pose for this transfer")
            bottom = self.pick_pose
        else:
            bottom_base = self.base(top)
            bottom_base[2] -= self.config[f"{kind}_descent_mm"] / 1000
            bottom = self.pose(bottom_base)
        self.hold(top)
        if kind == "pick":
            self.set_stage("pick_open")
            self.gripper.force(100)
            self.gripper.move(1000)
            matched_at = self.gripper.force(self.config["pick_grip_force"])
            if on_pick_ready is not None:
                # The callback must keep the arm at top and finish before descent.
                on_pick_ready(matched_at)
        self.set_stage(f"{kind}_descend")
        self.move(bottom, vertical=True)
        self.set_stage("pick_close" if kind == "pick" else "place_open")
        if kind == "place":
            self.gripper.force(100)
        if self.return_to_pick:
            # Sample the settled TCP in the same work frame, just before the gripper command.
            actual = list(self.check()["pose"])
            if kind == "pick":
                self.pick_pose = actual
            else:
                self.release_pose = actual
        if kind == "pick":
            # Even an uncertain command acknowledgement may mean it closed.
            self.holding_object_possible = True
        self.gripper.move(0 if kind == "pick" else 1000)
        if kind == "place":
            self.holding_object_possible = False
            self.release_completed = True
        self.set_stage(f"{kind}_lift")
        current = self.move(top, vertical=True)
        if kind == "place" and not leave_open:
            self.set_stage("place_close")
            self.gripper.move(0)
        return current

    def run(self):
        self.set_stage("checking")
        current = self.motion.settled(guard=self.guard)["pose"]
        self.hold(current)
        # Targets and gripper compatibility are checked before any movement.
        self.gripper.verify()
        self.set_stage("move_to_pick")
        current = self.horizontal(self.targets[0])
        current = self.cycle("pick", current)
        current = self.rotate(current)
        self.set_stage("move_to_place")
        current = self.horizontal(self.targets[1])
        current = self.cycle("place", current)
        final = self.check()["pose"]
        self.last_completed_stage = self.current_stage
        result = {"ok": True, "observation_id": self.metadata["observation_id"],
                "pick_pixel": self.pixels[0],
                "pick_base_xy_mm": (self.targets[0] * 1000).tolist(),
                "place_base_xy_mm": (self.targets[1] * 1000).tolist(),
                "final_pose": final, "grasp_checked": False, **self.progress()}
        if self.displacement_mm is None:
            result["place_pixel"] = self.pixels[1]
        else:
            result.update(delta_x=self.displacement_mm[0], delta_y=self.displacement_mm[1],
                          direction_reference="observation_image")
        return result
