"""Read-only Q1 physical posture estimate from the shared joints/IMU stream."""
import math

from common.vendor_runtime import action_schema, tool

KNEE_FOLDED_RAD = 1.5
KNEE_EXTENDED_RAD = 0.6
TORSO_TILT_DEG = 50.0
LOADED_EFFORT_NM = 5.0
_REQUIRED = (
    "left_knee_joint", "right_knee_joint",
    "left_hip_pitch_joint", "right_hip_pitch_joint",
)


def estimate_posture(joint_payload):
    """Classify one fresh `joints` payload; Q1 thresholds remain heuristic."""
    if not isinstance(joint_payload, dict) or joint_payload.get("state") != "live":
        return {"state": joint_payload.get("state", "waiting") if isinstance(joint_payload, dict) else "waiting",
                "posture": "unknown", "reason": "joint telemetry is not live"}
    imu_state = joint_payload.get("imu_state", "waiting")
    if imu_state != "live":
        state = "stale" if imu_state == "stale" else "waiting"
        return {"state": state, "posture": "unknown", "reason": "IMU telemetry is not live"}

    by_name = {str(joint.get("name")): joint for joint in joint_payload.get("joints", [])}
    missing = [name for name in _REQUIRED if name not in by_name]
    if missing:
        return {"state": "error", "posture": "unknown", "reason": "missing joints: " + ", ".join(missing)}

    try:
        knee = [float(by_name[name]["q"]) for name in _REQUIRED[:2]]
        hip = [float(by_name[name]["q"]) for name in _REQUIRED[2:]]
        effort = [abs(float(by_name[name]["tau"])) for name in _REQUIRED[:2]]
        quaternion = [float(value) for value in joint_payload["imu_quat"]]
        if len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion):
            raise ValueError("invalid IMU quaternion")
        w, x, y, z = quaternion
        norm = math.hypot(w, x, y, z)
        if norm < 1e-8:
            raise ValueError("zero-length IMU quaternion")
        w, x, y, z = (value / norm for value in (w, x, y, z))
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        sin_pitch = max(-1.0, min(1.0, 2 * (w * y - z * x)))
        pitch = math.asin(sin_pitch)
        if not all(math.isfinite(value) for value in knee + hip + effort):
            raise ValueError("non-finite joint sample")
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        return {"state": "error", "posture": "unknown", "reason": f"invalid joints/IMU sample: {exc}"}

    knee_mean = sum(knee) / 2
    hip_mean = sum(hip) / 2
    effort_mean = sum(effort) / 2
    roll_deg, pitch_deg = math.degrees(roll), math.degrees(pitch)
    if max(abs(roll_deg), abs(pitch_deg)) > TORSO_TILT_DEG:
        label = "lying"
    elif knee_mean > KNEE_FOLDED_RAD:
        label = "squat"
    elif knee_mean < KNEE_EXTENDED_RAD:
        label = "standing"
    else:
        label = "crouched"
    return {
        "state": "live",
        "posture": label,
        "loaded": effort_mean > LOADED_EFFORT_NM,
        "knee_rad": round(knee_mean, 3),
        "hip_pitch_rad": round(hip_mean, 3),
        "knee_effort_nm": round(effort_mean, 2),
        "torso_roll_deg": round(roll_deg, 1),
        "torso_pitch_deg": round(pitch_deg, 1),
        "classifier": "heuristic; thresholds require Q1 pose calibration",
        "source": "joints + IMU",
        "joint_age_s": joint_payload.get("age_s"),
        "imu_age_s": joint_payload.get("imu_age_s"),
    }


class PostureCard:
    PREFIX = "posture"

    def __init__(self, joints_card):
        self.joints_card = joints_card

    def get_tools(self):
        return [tool(
            "posture", "sensor",
            "启元 Q1 当前姿态估计（站立、蹲伏、下蹲、躺倒）；只读取关节与 IMU，阈值为待真机校准的启发式。",
            action_schema({"info": ([], "读取最新姿态估计")}, {}),
        )]

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action != "info":
            return None
        with self.joints_card.lock:
            payload = self.joints_card._payload()
        return estimate_posture(payload)
