"""Relative translation and rotation using the Q1 base odometry."""
import math
import os
import time
from collections import deque
from statistics import median

from loco_state import rpy_degrees


def angle_delta(end, start):
    return math.remainder(end - start, 360.0)


def displacement(start, end):
    heading = math.radians(start[4])
    dx, dy = end[2] - start[2], end[3] - start[3]
    return (dx * math.cos(heading) + dy * math.sin(heading),
            -dx * math.sin(heading) + dy * math.cos(heading))


def brake_sample(start, pose, command_ns):
    x, y = displacement(start, pose)
    return {"brake_forward_m": x, "brake_left_m": y,
            "brake_command_ns": str(command_ns), "brake_odom_ns": str(pose[1])}


def settled_sample(brake, forward, lateral, pose, ux, uy):
    dx = forward - brake["brake_forward_m"]
    dy = lateral - brake["brake_left_m"]
    return {**brake, "settled_odom_ns": str(pose[1]), "coast_forward_m": dx,
            "coast_left_m": dy, "coast_along_m": ux * dx + uy * dy}


def translation_velocity(x, y, turned, along, length, ux, uy, last_vy):
    # Follow a point 6 cm ahead on the requested line. The Q1 accepts either
    # zero or at least 0.2 m/s per axis; the deadband keeps shallow paths on line.
    lead = min(length, max(0.0, along) + 0.06)
    ex, ey = ux * lead - x, uy * lead - y
    yaw = math.radians(turned)
    c, s = math.cos(yaw), math.sin(yaw)
    body_x, body_y = ex * c + ey * s, -ex * s + ey * c
    speed = min(0.25, max(0.2, length - along))
    def command(error, direction):
        if ux and uy and error * direction < 0:
            # The axis is ahead of the lookahead point. Hold it while the other
            # axis catches up; reverse only for a real overshoot of the endpoint.
            endpoint = error + (length - lead) * direction
            if endpoint * math.copysign(1.0, direction) >= -0.02:
                return 0.0
        return math.copysign(speed, error) if abs(error) >= 0.010 else 0.0
    yaw_rate = -math.copysign(0.2, turned) if abs(turned) > 3 else 0.0
    vy = command(body_y, -ux * s + uy * c)
    if uy == 0:
        # Pure forward/reverse travel: stop correcting before starting the opposite sidestep.
        continuing = last_vy * body_y > 0
        threshold = 0.015 if continuing else 0.030
        vy = math.copysign(0.2, body_y) if abs(body_y) >= threshold else 0.0
    return command(body_x, ux * c + uy * s), vy, yaw_rate


class RelativeMotion:
    def __init__(self):
        self.pose = None
        self.imu = None
        self.last_stamp = None
        self.coast = {1: deque(maxlen=3), -1: deque(maxlen=3)}
        # Seed only forward travel with the installation's measured stopping distance.
        # Subsequent qualifying runs replace it in the same rolling window.
        self.forward_coast_left = float(os.environ.get("Q1_FORWARD_COAST_LEFT_M", "0"))
        if not math.isfinite(self.forward_coast_left):
            raise ValueError("Q1_FORWARD_COAST_LEFT_M must be finite")
        forward_coast = os.environ.get("Q1_FORWARD_COAST_M")
        if forward_coast is not None:
            value = float(forward_coast)
            if not math.isfinite(value) or value < 0:
                raise ValueError("Q1_FORWARD_COAST_M must be a finite nonnegative distance")
            self.coast[1].append(value)

    def observe(self, stamp, pose, twist):
        if pose is None or stamp <= 0:
            self.pose = None
            return
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        x, y, _ = pose["position"]
        yaw = rpy_degrees(pose["quaternion"])["yaw"]
        self.pose = (time.monotonic(), stamp, x, y, yaw)

    def observe_imu(self, msg):
        q = msg.pose.pose.orientation
        values = (q.x, q.y, q.z, q.w)
        if all(map(math.isfinite, values)) and any(values):
            self.imu = (time.monotonic(), rpy_degrees(values)["yaw"])

    def current(self):
        pose = self.pose
        if pose is None or time.monotonic() - pose[0] > 0.5:
            raise ValueError("未收到新鲜的 Q1 /odom 位姿")
        return pose

    def imu_yaw(self):
        sample = self.imu
        if sample and time.monotonic() - sample[0] <= 0.5:
            return sample[1]
        return None

    def run(self, controller, action, args):
        from motion import SOURCE, WALK, ZERO, McActionStatus

        turning = action == "rotate"
        if turning:
            target = args["angle_deg"]
        else:
            target = math.hypot(args["x_m"], args["y_m"])
            ux, uy = args["x_m"] / target, args["y_m"] / target
        sign = math.copysign(1, target)
        tolerance = 3.0 if turning else 0.035
        start = previous = self.current()
        initial_imu = self.imu_yaw()
        turned = 0.0
        started = last_progress = time.monotonic()
        best = 0.0
        brake_time = quiet_pose = None
        owns_input = False
        next_publish = started
        last_velocity = ZERO
        brake = {}
        longitudinal = not turning and args["y_m"] == 0
        samples = self.coast[ux] if longitudinal else ()
        coast_estimate = max(0.015, median(samples)) if samples else 0.02
        previous_along = advance = along_speed = 0.0
        source_origin = start[0]
        calibration_valid = False
        while not controller.cancel.is_set():
            now = time.monotonic()
            pose = self.current()
            _, stamp, x, y, yaw = pose
            native = controller.sample
            if not native or now - native[0] > 0.5:
                raise RuntimeError("运控状态过期")
            state = native[1]
            if (state.is_fallen or state.lift_state.is_lifted or state.action_info.action_desc != WALK
                    or state.action_info.status.value != McActionStatus.RUNNING):
                raise RuntimeError("行走模式或姿态已改变")
            if state.input_source.name == SOURCE:
                owns_input = owns_input or native[0] >= started
            elif brake_time is None and (owns_input or now - started > 1.0):
                raise RuntimeError("移动卡未持有运控输入源")
            if brake and state.input_source.name != SOURCE:
                calibration_valid = False
            step_yaw = angle_delta(yaw, previous[4])
            dt = (stamp - previous[1]) * 1e-9
            step_m = math.hypot(x - previous[2], y - previous[3])
            if dt < 0 or dt > 0.5 or step_m > 0.04 + dt or abs(step_yaw) > 5 + 120 * dt:
                raise RuntimeError("里程计位姿不连续")
            turned += step_yaw
            previous = pose
            forward, lateral = displacement(start, pose)
            result = {**args, "odom_forward_m": forward, "odom_left_m": lateral, "odom_turn_deg": turned}
            if turning:
                measured = turned
                result["error_deg"] = turned - target
                endpoint_error = abs(turned - target)
            else:
                measured = forward * ux + lateral * uy
                cross_track = -forward * uy + lateral * ux
                ex, ey = forward - args["x_m"], lateral - args["y_m"]
                endpoint_error = math.hypot(ex, ey)
                result.update(error_x_m=ex, error_y_m=ey, position_error_m=endpoint_error,
                              error_m=measured - target, cross_track_m=cross_track)
            remaining = sign * (target - measured)
            end_imu = self.imu_yaw()
            if initial_imu is not None and end_imu is not None:
                imu_delta = angle_delta(end_imu, initial_imu)
                result["imu_turn_deg"] = turned + angle_delta(imu_delta, turned)
            if turning:
                brake_distance = min(tolerance, 1.5 + abs(step_yaw))
            else:
                if dt > 0:
                    advance = max(0.0, measured - previous_along)
                    previous_along = measured
                    along_speed = min(advance / dt, math.hypot(*last_velocity[:2]))
                # Align source intervals to the earliest delivery seen this run.
                # Only the braking decision interpolates between odometry frames.
                source_elapsed = (stamp - start[1]) * 1e-9
                source_origin = min(source_origin, pose[0] - source_elapsed)
                sample_age = max(0.0, now - (source_origin + source_elapsed))
                unseen_travel = along_speed * sample_age
                brake_distance = min(target / 2, coast_estimate + min(advance, 0.015) + unseen_travel)
            first_zero = brake_time is None and remaining <= brake_distance
            if first_zero:
                brake_time = next_publish = now
            result.update(brake)
            velocity = ZERO
            if brake_time is not None:
                if state.is_moving:
                    quiet_pose = None
                elif (quiet_pose is None or math.hypot(x - quiet_pose[2], y - quiet_pose[3]) > 0.005
                      or abs(angle_delta(yaw, quiet_pose[4])) > 1.0):
                    quiet_pose = pose
                if quiet_pose is not None and pose[0] - quiet_pose[0] >= 0.6:
                    if not turning:
                        result.update(settled_sample(brake, forward, lateral, pose, ux, uy))
                        if calibration_valid and abs(turned) <= 3 and abs(cross_track) <= tolerance and not controller.cancel.is_set():
                            samples.append(result["coast_along_m"])
                    if endpoint_error > tolerance or (not turning and abs(turned) > 3):
                        result["message"] = "停稳后的里程计偏差超出容差"
                    return result
                if now - brake_time > 4:
                    return {**result, "message": "等待机器人收步超时"}
            else:
                if sign * measured > best + (0.5 if turning else 0.005):
                    best, last_progress = sign * measured, now
                if now - last_progress > 2.5 or now - started > 30:
                    return {**result, "message": "里程计未显示持续进展或动作超时"}
                if turning:
                    velocity = (0.0, 0.0, sign * min(0.5, max(0.2, math.radians(remaining))))
                else:
                    if abs(turned) > 25 or abs(cross_track) > 0.12:
                        return {**result, "message": "直行方向偏离目标"}
                    steering_y = lateral
                    if longitudinal and ux > 0:
                        # Build an offset along the approach so lateral drift during
                        # the final zero can carry the base back toward the line.
                        brake_at = target - min(target / 2, coast_estimate)
                        fraction = min(1.0, max(0.0, measured / brake_at))
                        steering_y += self.forward_coast_left * fraction
                    velocity = translation_velocity(forward, steering_y, turned, measured, target, ux, uy, last_velocity[1])
            with controller.lock:
                if controller.cancel.is_set():
                    break
                # Refresh the setpoint at 10 Hz; issue the first braking zero immediately.
                if now >= next_publish:
                    if first_zero and not turning:
                        brake = brake_sample(start, self.current(), time.time_ns())
                        brake["brake_lead_m"] = brake_distance
                        brake["brake_odom_age_s"] = sample_age
                        result.update(brake)
                        calibration_valid = (longitudinal and owns_input and state.input_source.name == SOURCE
                                             and math.isclose(last_velocity[0] * ux, 0.2)
                                             and last_velocity[1:] == (0., 0.) and unseen_travel <= 0.01)
                    controller.publish(velocity)
                    last_velocity = velocity
                    next_publish = now + 0.1
                controller.state = {"state": "publishing", "busy": True, "action": action, **result}
            controller.cancel.wait(0.02)
        return {}
