"""Adaptive contact-stop XHand Lite grasp card for RobotEra Q5.

Complements the open-loop ``hand_control`` and ``hand_gesture`` cards with a
two-phase compliant grasp tailored to tabletop objects such as mineral water
bottles:

1. **Thumb opposition pre-positioning** (``prepare`` or phase 1 of ``grasp``):
   opens the four fingers and ``thumb_bend_joint`` while rotating
   ``thumb_rota_joint1`` into palmar opposition (~0.90 rad) so the hand forms a
   C-shaped opening instead of pushing cylindrical objects away.
2. **Per-finger contact-stop closing** (``grasp``):
   advances closing joints at 20 Hz and monitors live ``/joint_states`` feedback
   for both closing resistance effort (negative polarity on XHand Lite) and
   position-lag stall. Each digit freezes independently with a small compliant
   preload as soon as it contacts the object, conforming to the bottle contour
   without crushing thin plastic or stalling motors at full curl, and reports
   ``grasped: true/false`` to distinguish a real grasp from an empty closure.
"""

from __future__ import annotations

from collections import deque
import math
import threading
import time
import uuid

from control_contract import q5_active_status, q5_is_control_ready
from hand_command import HAND_JOINTS, failure, finite_number, get_router
from q5_acp import notify as _acp_notify

CARD = "hand_grasp"
TYPE = "actuator"
DESC = (
    "Q5 XHand Lite 自适应抓握：先将拇指旋至对掌虎口位，再逐指监测力矩与位置阻滞实现接触即停，"
    "支持抓水瓶等柱状包络（cylinder）与二指捏取（pinch），返回是否抓到物体（grasped）并支持安全松开。"
)

HAND_SIDES = ("left", "right", "both")
GRASP_MODES = ("cylinder", "pinch")
TIGHTNESS_TIERS = ("gentle", "normal", "firm")

# Calibrated from Q5 #010 38-min hardware telemetry:
# - thumb_rota_joint1 hits a lower mechanical stop around 0.06 rad (+244 effort),
#   and moves freely in [0.12, 1.00] rad (opposition sits cleanly at 0.85-0.95 rad).
# - left_hand_thumb_bend_joint reaches a palmar stop around 0.77 rad (-908 effort),
#   so thumb_bend closing is capped at 0.68 rad by default to prevent self-collision.
# - Closing resistance on XHand Lite produces negative effort; ring/pinky motors
#   have lower current scale (~100-220 max) than thumb/index/middle (~330-1000).
DEFAULT_OPPOSITION_RAD = {
    "cylinder": 0.90,
    "pinch": 0.82,
}
DEFAULT_PINCH_PARK_RAD = 0.08
DEFAULT_RELEASE_THUMB_ROTA_RAD = 0.15

BASE_CONTACT_EFFORT = {
    "hand_thumb_bend_joint": 180.0,
    "hand_index_joint1": 180.0,
    "hand_mid_joint1": 135.0,
    "hand_ring_joint1": 90.0,
    "hand_pinky_joint1": 90.0,
}

TIGHTNESS_PROFILES = {
    "gentle": {"effort_scale": 0.75, "preload_rad": 0.025},
    "normal": {"effort_scale": 1.00, "preload_rad": 0.045},
    "firm": {"effort_scale": 1.30, "preload_rad": 0.070},
}

CLOSING_SUFFIXES = {
    "cylinder": (
        "hand_thumb_bend_joint",
        "hand_index_joint1",
        "hand_mid_joint1",
        "hand_ring_joint1",
        "hand_pinky_joint1",
    ),
    "pinch": (
        "hand_thumb_bend_joint",
        "hand_index_joint1",
    ),
}
PARKED_SUFFIXES = {
    "cylinder": (),
    "pinch": (
        "hand_mid_joint1",
        "hand_ring_joint1",
        "hand_pinky_joint1",
    ),
}


def _hands_for_side(side: str) -> tuple[str, ...]:
    if side == "left":
        return ("left",)
    if side == "right":
        return ("right",)
    return ("left", "right")


def _step_toward(current: float, target: float, max_step: float) -> float:
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


def _sample_token(snap: dict) -> tuple | None:
    """Extract an identity token for a specific /joint_states ROS message.

    ``Q5SdkClient.snapshot()`` keeps ``fresh=True`` for 5000 ms (a display-card
    threshold). Closed-loop contact detection must verify that each sample came
    from a newly received ROS message rather than re-appending the same cached
    snapshot on multiple 20 Hz ticks.
    """
    seq = snap.get("seq")
    if isinstance(seq, int) and not isinstance(seq, bool):
        return ("seq", seq)
    msg_ts = snap.get("message_timestamp_ms")
    rx_ts = snap.get("received_at_ms")
    if msg_ts is not None or rx_ts is not None:
        return ("ts", msg_ts, rx_ts)
    return None


class Plugin:
    """Adaptive contact-stop grasp card sharing Q5's HandCommandRouter."""

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        executor,
        client,
        *,
        gate_http_responses: bool = False,
    ):
        del namespace
        self._client = client
        self._router = get_router(client, executor)
        self._gate_http_responses = bool(gate_http_responses)

        self._min_position = finite_number(plugin_config.get("min_position_rad", 0.0), "min_position_rad")
        self._max_finger_curl = finite_number(plugin_config.get("max_finger_curl_rad", 0.88), "max_finger_curl_rad")
        self._max_thumb_bend = finite_number(plugin_config.get("max_thumb_bend_rad", 0.68), "max_thumb_bend_rad")
        self._max_position = finite_number(plugin_config.get("max_position_rad", 1.0), "max_position_rad")
        self._prep_step = finite_number(plugin_config.get("prep_step_rad", 0.04), "prep_step_rad")
        self._close_step = finite_number(plugin_config.get("close_step_rad", 0.020), "close_step_rad")
        self._publish_rate = finite_number(plugin_config.get("publish_rate_hz", 20.0), "publish_rate_hz")
        self._hold_repetitions = int(plugin_config.get("hold_repetitions", 3))
        self._min_contact_angle = finite_number(plugin_config.get("min_contact_angle_rad", 0.12), "min_contact_angle_rad")
        self._min_closing_travel = finite_number(plugin_config.get("min_closing_travel_rad", 0.05), "min_closing_travel_rad")
        self._stall_lag = finite_number(plugin_config.get("stall_lag_rad", 0.075), "stall_lag_rad")
        self._stall_spread = finite_number(plugin_config.get("stall_spread_rad", 0.015), "stall_spread_rad")
        self._stall_frames = int(plugin_config.get("stall_frames", 4))
        self._effort_confirm_frames = int(plugin_config.get("effort_confirm_frames", 2))
        self._opposition_ready_min = finite_number(plugin_config.get("opposition_ready_min_rad", 0.72), "opposition_ready_min_rad")
        self._settle_tolerance_rad = finite_number(plugin_config.get("settle_tolerance_rad", 0.08), "settle_tolerance_rad")
        self._settle_timeout_s = finite_number(plugin_config.get("settle_timeout_s", 1.2), "settle_timeout_s")
        self._feedback_timeout_s = finite_number(plugin_config.get("feedback_timeout_s", 0.5), "feedback_timeout_s")
        self._response_gate_timeout_s = finite_number(plugin_config.get("response_gate_timeout_s", 2.0), "response_gate_timeout_s")

        if not (
            0.0 <= self._min_position < self._max_thumb_bend <= self._max_position
            and self._min_position < self._max_finger_curl <= self._max_position
            and min(
                self._prep_step,
                self._close_step,
                self._publish_rate,
                self._stall_lag,
                self._settle_tolerance_rad,
                self._settle_timeout_s,
                self._feedback_timeout_s,
            ) > 0.0
            and self._stall_spread >= 0.0
            and self._hold_repetitions >= 1
            and self._stall_frames >= 2
            and self._effort_confirm_frames >= 1
        ):
            raise ValueError("hand_grasp configuration bounds or rates are invalid")

        raw_efforts = plugin_config.get("contact_efforts")
        self._contact_efforts = dict(BASE_CONTACT_EFFORT)
        if isinstance(raw_efforts, dict):
            for suffix, val in raw_efforts.items():
                if suffix in self._contact_efforts:
                    num = finite_number(val, f"contact_efforts.{suffix}")
                    if num <= 0:
                        raise ValueError(f"contact_efforts.{suffix} must be positive")
                    self._contact_efforts[suffix] = num

        self._lock = threading.Lock()
        self._stop_event: threading.Event | None = None
        self._motion_thread: threading.Thread | None = None
        self._status: dict = {
            "state": "idle",
            "action": None,
            "last_result": None,
            "updated_at_ms": int(time.time() * 1000),
        }
        self._response_gates_lock = threading.Lock()
        self._response_gates: dict[str, threading.Event] = {}

    def get_tool(self) -> dict:
        return {
            "name": CARD,
            "type": TYPE,
            "multiInstance": False,
            "description": DESC,
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "prepare", "grasp", "release", "cancel", "info"],
                        "oneOf": [
                            {"const": "start", "title": "检查连接状态"},
                            {"const": "prepare", "title": "张开虎口预备（拇指对掌）"},
                            {"const": "grasp", "title": "自适应抓握（接触即停）"},
                            {"const": "release", "title": "安全松开"},
                            {"const": "cancel", "title": "取消并保持当前位置"},
                            {"const": "info", "title": "查看抓握状态"},
                        ],
                    },
                    "side": {
                        "type": "string",
                        "title": "执行手",
                        "enum": list(HAND_SIDES),
                        "oneOf": [
                            {"const": "right", "title": "右手"},
                            {"const": "left", "title": "左手"},
                            {"const": "both", "title": "双手"},
                        ],
                        "default": "right",
                        "description": "选择执行抓握的手（默认右手 right）。",
                    },
                    "mode": {
                        "type": "string",
                        "title": "抓握构型",
                        "enum": list(GRASP_MODES),
                        "oneOf": [
                            {"const": "cylinder", "title": "柱状包络（矿泉水瓶/杯子）"},
                            {"const": "pinch", "title": "二指捏取（细小物件）"},
                        ],
                        "default": "cylinder",
                        "description": "cylinder 为五指对掌包络抓瓶，pinch 为拇指+食指精细捏取。",
                    },
                    "tightness": {
                        "type": "string",
                        "title": "夹持力度",
                        "enum": list(TIGHTNESS_TIERS),
                        "oneOf": [
                            {"const": "gentle", "title": "轻柔（薄壁软瓶/纸杯）"},
                            {"const": "normal", "title": "标准（500ml 矿泉水瓶）"},
                            {"const": "firm", "title": "紧握（较重硬质物体）"},
                        ],
                        "default": "normal",
                        "description": "调节接触判据阈值与接触后的保持预紧角，默认 normal。",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {"params": [], "description": "检查手部控制通道与机器人安全状态。"},
                    "prepare": {
                        "params": ["side", "mode"],
                        "description": "张开手指并将拇指旋至对掌位，形成 C 字形虎口以便接近水瓶。",
                    },
                    "grasp": {
                        "params": ["side", "mode", "tightness"],
                        "description": "逐指收拢并在检测到接触力矩或阻滞时独立锁紧，完成后在 ACP 结果中报告 grasped。",
                    },
                    "release": {
                        "params": ["side"],
                        "description": "先退回弯曲手指释放物体，再收回拇指对掌角。",
                    },
                    "cancel": {"params": [], "description": "立即中断当前收拢并保持当前实际位置。"},
                    "info": {"params": [], "description": "查看当前抓握状态、上次抓握结果及安全门禁。"},
                },
                "x-completion": {
                    "actions": ["prepare", "grasp", "release"],
                    "timeout": 20,
                },
                "x-resource": "hand",
            },
        }

    def response_sent(self, action_id: str) -> None:
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
        if gate is not None:
            gate.set()

    def _register_gate(self, action_id: str) -> threading.Event:
        gate = threading.Event()
        if not self._gate_http_responses:
            gate.set()
        with self._response_gates_lock:
            self._response_gates[action_id] = gate
        return gate

    def _await_and_pop_gate(self, action_id: str) -> None:
        with self._response_gates_lock:
            gate = self._response_gates.get(action_id)
        if gate is not None:
            gate.wait(timeout=self._response_gate_timeout_s)
        with self._response_gates_lock:
            self._response_gates.pop(action_id, None)

    def _safety(self) -> dict:
        status = self._router.status()
        status.update({
            "control_mode": "adaptive_contact_grasp",
            "command_message": "xbot_common_interfaces/msg/HybridJointCommand",
            "lifecycle_state": self._client.get_lifecycle_state(),
            "joint_state_fresh": bool(self._client.snapshot().get("fresh", False)),
            "q5_fsm": q5_active_status(self._client),
            "limits": {
                "min_position_rad": self._min_position,
                "max_finger_curl_rad": self._max_finger_curl,
                "max_thumb_bend_rad": self._max_thumb_bend,
                "max_position_rad": self._max_position,
                "close_step_rad": self._close_step,
                "publish_rate_hz": self._publish_rate,
            },
        })
        return status

    def _read_hand_feedback(
        self,
        hands: tuple[str, ...],
    ) -> tuple[dict[str, float] | None, dict[str, float] | None, tuple | None, dict | None]:
        status = self._safety()
        if not status["ros_publisher_available"]:
            return None, None, None, failure("ROS_UNAVAILABLE", "Q5 hand command publisher is unavailable", status=status)
        if status["lifecycle_state"] != "active":
            return None, None, None, failure("LIFECYCLE_NOT_ACTIVE", "Q5 motion_manager must be active before hand grasp", status=status)
        q5_ready, q5_status = q5_is_control_ready(self._client)
        if not q5_ready:
            return None, None, None, failure(
                "Q5_FSM_NOT_READY",
                "Q5 /xbot_state must be fresh and READY or ACTIVE before hand grasp",
                status={**status, "q5_fsm": q5_status},
            )
        snap = self._client.snapshot()
        if not snap.get("fresh"):
            return None, None, None, failure("JOINT_STATE_UNAVAILABLE", "Refusing hand grasp without fresh /joint_states", status=status)
        age_ms = snap.get("age_ms")
        max_age_ms = self._feedback_timeout_s * 1000.0
        if isinstance(age_ms, (int, float)) and not isinstance(age_ms, bool) and age_ms > max_age_ms:
            return None, None, None, failure(
                "JOINT_STATE_STALE",
                f"Q5 /joint_states age ({age_ms} ms) exceeds closed-loop budget ({max_age_ms:g} ms)",
                age_ms=age_ms,
                max_age_ms=max_age_ms,
            )

        joints = snap.get("joints") or {}
        efforts = snap.get("efforts") or {}
        required = [
            name for name in HAND_JOINTS
            if any(name.startswith(f"{hand}_") for hand in hands)
        ]
        missing = [name for name in required if name not in joints]
        if missing:
            return None, None, None, failure(
                "JOINT_UNAVAILABLE",
                "Requested XHand Lite joints are absent from /joint_states",
                missing_joints=missing,
            )
        pos_out: dict[str, float] = {}
        invalid: list[str] = []
        for name in required:
            raw_pos = joints[name]
            if isinstance(raw_pos, bool) or not isinstance(raw_pos, (int, float)) or not math.isfinite(float(raw_pos)):
                invalid.append(name)
            else:
                pos_out[name] = float(raw_pos)
        if invalid:
            return None, None, None, failure(
                "JOINT_STATE_INVALID",
                "Q5 /joint_states contains non-finite hand joint position",
                invalid_joints=invalid,
            )
        eff_out = {}
        for name in required:
            raw_eff = efforts.get(name)
            if isinstance(raw_eff, (int, float)) and not isinstance(raw_eff, bool) and math.isfinite(float(raw_eff)):
                eff_out[name] = float(raw_eff)
        return pos_out, eff_out, _sample_token(snap), None

    def _joint_max_curl(self, joint_name: str) -> float:
        if joint_name.endswith("hand_thumb_bend_joint"):
            return self._max_thumb_bend
        return self._max_finger_curl

    def _clamp_joint(self, joint_name: str, angle: float) -> float:
        upper = self._max_position if joint_name.endswith("hand_thumb_rota_joint1") else self._joint_max_curl(joint_name)
        return max(self._min_position, min(upper, float(angle)))

    def _interpolate_segment(
        self,
        stop_event: threading.Event,
        hands: tuple[str, ...],
        start_pos: dict[str, float],
        target_pos: dict[str, float],
        step_rad: float,
    ) -> tuple[dict[str, float], dict | None]:
        keys = list(target_pos)
        max_delta = max((abs(target_pos[k] - start_pos[k]) for k in keys), default=0.0)
        steps = max(int(math.ceil(max_delta / step_rad)), 1)
        dt = 1.0 / self._publish_rate
        last_cmd = dict(start_pos)
        for index in range(1, steps + 1):
            if stop_event.is_set():
                return last_cmd, None
            _, _, _, err = self._read_hand_feedback(hands)
            if err is not None:
                return last_cmd, err
            ratio = index / steps
            cmd = {k: start_pos[k] + (target_pos[k] - start_pos[k]) * ratio for k in keys}
            if not self._router.publish(cmd):
                return last_cmd, failure("PUBLISH_FAILED", "Failed to publish XHand Lite command")
            last_cmd = cmd
            if index < steps and stop_event.wait(dt):
                return last_cmd, None
        return last_cmd, None

    def _hold_pose(
        self, hands: tuple[str, ...], pose: dict[str, float],
        stop_event: threading.Event | None = None,
    ) -> dict | None:
        dt = 1.0 / self._publish_rate
        for index in range(self._hold_repetitions):
            if stop_event is not None and stop_event.is_set():
                return None
            _, _, _, err = self._read_hand_feedback(hands)
            if err is not None:
                return err
            if not self._router.publish(pose):
                return failure("PUBLISH_FAILED", "Failed to hold XHand Lite pose")
            if index + 1 < self._hold_repetitions:
                if stop_event is None:
                    time.sleep(dt)
                elif stop_event.wait(dt):
                    return None
        _, _, _, err = self._read_hand_feedback(hands)
        return err

    def _wait_hand_settled(
        self,
        stop_event: threading.Event,
        hands: tuple[str, ...],
        target_pose: dict[str, float],
        baseline_token: tuple | None,
    ) -> tuple[dict[str, float] | None, dict | None]:
        """Verify physical XHand Lite feedback reached ``target_pose`` on a post-command ROS message."""
        deadline = time.monotonic() + self._settle_timeout_s
        dt = 1.0 / self._publish_rate
        saw_new_sample = False
        last_max_err = math.inf
        last_errors: dict[str, float] = {}
        while True:
            if stop_event.is_set():
                return None, None
            live_pos, _, token, err = self._read_hand_feedback(hands)
            if err is not None or live_pos is None:
                return None, err
            if token is not None and token != baseline_token:
                saw_new_sample = True
                last_errors = {j: round(abs(live_pos[j] - target_pose[j]), 4) for j in target_pose}
                last_max_err = max(last_errors.values(), default=0.0)
                if last_max_err <= self._settle_tolerance_rad:
                    return {j: round(live_pos[j], 4) for j in target_pose}, None
            if time.monotonic() >= deadline:
                if not saw_new_sample:
                    return None, failure(
                        "JOINT_STATE_STALE",
                        "No new /joint_states ROS message arrived to verify hand pose",
                    )
                return None, failure(
                    "SETTLE_TIMEOUT",
                    "XHand Lite joints did not reach target pose within settle tolerance",
                    max_error_rad=round(last_max_err, 4),
                    tolerance_rad=self._settle_tolerance_rad,
                    joint_errors=last_errors,
                )
            if not self._router.publish(target_pose):
                return None, failure("PUBLISH_FAILED", "Failed to publish hand hold command while settling")
            if stop_event.wait(dt):
                return None, None

    def _prepare_targets(self, hands: tuple[str, ...], mode: str) -> tuple[dict[str, float], dict[str, float]]:
        """Build two-stage open+opposition targets: stage 1 opens fingers, stage 2 rotates thumb."""
        opposition = min(self._max_position, DEFAULT_OPPOSITION_RAD[mode])
        park_rad = min(self._max_finger_curl, DEFAULT_PINCH_PARK_RAD) if mode == "pinch" else self._min_position
        stage1: dict[str, float] = {}
        stage2: dict[str, float] = {}
        for hand in hands:
            stage1[f"{hand}_hand_thumb_bend_joint"] = self._min_position
            stage2[f"{hand}_hand_thumb_bend_joint"] = self._min_position
            stage2[f"{hand}_hand_thumb_rota_joint1"] = opposition
            for suffix in CLOSING_SUFFIXES[mode]:
                if suffix != "hand_thumb_bend_joint":
                    stage1[f"{hand}_{suffix}"] = self._min_position
                    stage2[f"{hand}_{suffix}"] = self._min_position
            for suffix in PARKED_SUFFIXES[mode]:
                stage1[f"{hand}_{suffix}"] = park_rad
                stage2[f"{hand}_{suffix}"] = park_rad
        return stage1, stage2

    def _run_prepare(self, stop_event: threading.Event, hands: tuple[str, ...], mode: str, action_id: str) -> None:
        error: dict | None = None
        last_cmd: dict[str, float] = {}
        actual_settled: dict[str, float] | None = None
        try:
            pos, _, baseline_token, err = self._read_hand_feedback(hands)
            if err is not None or pos is None:
                error = err
                return
            if baseline_token is None:
                error = failure(
                    "JOINT_STATE_UNAVAILABLE",
                    "Q5 /joint_states snapshot is missing message sequence/timestamp metadata",
                )
                return
            stage1, stage2 = self._prepare_targets(hands, mode)
            # Keep current thumb rotation while uncurling fingers first so thumb never sweeps through closed fingers.
            for hand in hands:
                rota_key = f"{hand}_hand_thumb_rota_joint1"
                stage1[rota_key] = self._clamp_joint(rota_key, pos[rota_key])
            last_cmd, error = self._interpolate_segment(stop_event, hands, pos, stage1, self._prep_step)
            if error is not None or stop_event.is_set():
                return
            last_cmd, error = self._interpolate_segment(stop_event, hands, last_cmd, stage2, self._prep_step)
            if error is not None or stop_event.is_set():
                return
            error = self._hold_pose(hands, stage2, stop_event)
            if error is not None or stop_event.is_set():
                return
            last_cmd = dict(stage2)
            actual_settled, error = self._wait_hand_settled(stop_event, hands, stage2, baseline_token)
        except Exception as exc:
            error = failure("UNEXPECTED_ERROR", f"{type(exc).__name__}: {exc}")
        finally:
            verified_prepared = (
                error is None and not stop_event.is_set() and actual_settled is not None
            )
            self._finalize_worker(
                stop_event=stop_event,
                hands=hands,
                action_name="prepare",
                action_id=action_id,
                last_cmd=last_cmd,
                error=error,
                extra_payload={
                    "sides": list(hands),
                    "mode": mode,
                    "prepared": verified_prepared,
                    "targets_rad": dict(last_cmd),
                    "actual_positions_rad": actual_settled,
                },
            )

    def _run_release(self, stop_event: threading.Event, hands: tuple[str, ...], action_id: str) -> None:
        error: dict | None = None
        last_cmd: dict[str, float] = {}
        actual_open: dict[str, float] | None = None
        try:
            pos, _, baseline_token, err = self._read_hand_feedback(hands)
            if err is not None or pos is None:
                error = err
                return
            if baseline_token is None:
                error = failure(
                    "JOINT_STATE_UNAVAILABLE",
                    "Q5 /joint_states snapshot is missing message sequence/timestamp metadata",
                )
                return
            # Stage 1: open flexing fingers and thumb_bend first while keeping thumb_rota steady.
            stage1 = dict(pos)
            stage2: dict[str, float] = {}
            relax_rota = self._clamp_joint("right_hand_thumb_rota_joint1", DEFAULT_RELEASE_THUMB_ROTA_RAD)
            for hand in hands:
                for suffix in (
                    "hand_thumb_bend_joint",
                    "hand_index_joint1",
                    "hand_mid_joint1",
                    "hand_ring_joint1",
                    "hand_pinky_joint1",
                ):
                    j = f"{hand}_{suffix}"
                    stage1[j] = self._min_position
                    stage2[j] = self._min_position
                rota_j = f"{hand}_hand_thumb_rota_joint1"
                stage1[rota_j] = self._clamp_joint(rota_j, pos[rota_j])
                stage2[rota_j] = relax_rota

            last_cmd, error = self._interpolate_segment(stop_event, hands, pos, stage1, self._prep_step)
            if error is not None or stop_event.is_set():
                return
            last_cmd, error = self._interpolate_segment(stop_event, hands, last_cmd, stage2, self._prep_step)
            if error is not None or stop_event.is_set():
                return
            error = self._hold_pose(hands, stage2, stop_event)
            if error is not None or stop_event.is_set():
                return
            last_cmd = dict(stage2)
            actual_open, error = self._wait_hand_settled(stop_event, hands, stage2, baseline_token)
        except Exception as exc:
            error = failure("UNEXPECTED_ERROR", f"{type(exc).__name__}: {exc}")
        finally:
            verified_open = (
                error is None and not stop_event.is_set() and actual_open is not None
            )
            self._finalize_worker(
                stop_event=stop_event,
                hands=hands,
                action_name="release",
                action_id=action_id,
                last_cmd=last_cmd,
                error=error,
                extra_payload={
                    "sides": list(hands),
                    "released": verified_open,
                    "actual_positions_rad": actual_open,
                },
            )

    def _run_grasp(
        self,
        stop_event: threading.Event,
        hands: tuple[str, ...],
        mode: str,
        tightness: str,
        action_id: str,
    ) -> None:
        error: dict | None = None
        last_cmd: dict[str, float] = {}
        hand_reports: dict[str, dict] = {}
        grasped_overall = False
        try:
            pos, _, last_token, err = self._read_hand_feedback(hands)
            if err is not None or pos is None:
                error = err
                return
            if last_token is None:
                error = failure(
                    "JOINT_STATE_UNAVAILABLE",
                    "Q5 /joint_states snapshot is missing message sequence/timestamp metadata",
                )
                return

            profile = TIGHTNESS_PROFILES[tightness]
            effort_scale = profile["effort_scale"]
            preload_rad = profile["preload_rad"]
            opposition_target = min(self._max_position, DEFAULT_OPPOSITION_RAD[mode])
            park_rad = min(self._max_finger_curl, DEFAULT_PINCH_PARK_RAD)

            # Phase 1: if thumb is below opposition_ready_min, fingers started fully clenched, or any
            # joint lies outside command bounds by more than prep_step, smoothly transition first.
            needs_prep = False
            prep_pose = {k: self._clamp_joint(k, v) for k, v in pos.items()}
            for k, v in pos.items():
                if abs(prep_pose[k] - v) > self._prep_step + 1e-9:
                    needs_prep = True
            for hand in hands:
                rota_j = f"{hand}_hand_thumb_rota_joint1"
                closing_joints = [f"{hand}_{s}" for s in CLOSING_SUFFIXES[mode]]
                already_clenched = all(pos[j] >= self._joint_max_curl(j) - 0.12 for j in closing_joints)
                if already_clenched:
                    for j in closing_joints:
                        prep_pose[j] = self._min_position
                    needs_prep = True
                for s in PARKED_SUFFIXES[mode]:
                    park_j = f"{hand}_{s}"
                    if abs(pos[park_j] - park_rad) > self._prep_step + 1e-9:
                        prep_pose[park_j] = park_rad
                        needs_prep = True
                if pos[rota_j] < self._opposition_ready_min:
                    prep_pose[rota_j] = opposition_target
                    needs_prep = True

            if needs_prep:
                # Open any clenched fingers first before rotating thumb across.
                unclench_pose = dict(prep_pose)
                for hand in hands:
                    rota_j = f"{hand}_hand_thumb_rota_joint1"
                    unclench_pose[rota_j] = self._clamp_joint(rota_j, pos[rota_j])
                last_cmd, error = self._interpolate_segment(stop_event, hands, pos, unclench_pose, self._prep_step)
                if error is not None or stop_event.is_set():
                    return
                last_cmd, error = self._interpolate_segment(stop_event, hands, last_cmd, prep_pose, self._prep_step)
                if error is not None or stop_event.is_set():
                    return
                _, error = self._wait_hand_settled(stop_event, hands, prep_pose, last_token)
                if error is not None or stop_event.is_set():
                    return
                pos, _, last_token, err = self._read_hand_feedback(hands)
                if err is not None or pos is None:
                    error = err
                    return
                if last_token is None:
                    error = failure(
                        "JOINT_STATE_UNAVAILABLE",
                        "Q5 /joint_states snapshot is missing message sequence/timestamp metadata",
                    )
                    return
            else:
                last_cmd = {k: self._clamp_joint(k, v) for k, v in pos.items()}

            # Phase 2: progressive per-joint adaptive closing gated on distinct ROS /joint_states messages.
            # Any remaining thumb opposition (e.g. 0.72 -> 0.90 rad) or parked-finger offset is stepped
            # smoothly within prep_step / close_step rather than snapped in a single tick.
            closing_map: dict[str, list[str]] = {
                hand: [f"{hand}_{s}" for s in CLOSING_SUFFIXES[mode]]
                for hand in hands
            }
            all_closing = [j for joints in closing_map.values() for j in joints]
            start_angles = {j: pos[j] for j in all_closing}
            cmd_pose = dict(last_cmd)
            aux_targets: list[tuple[str, float, float]] = []
            for hand in hands:
                rota_j = f"{hand}_hand_thumb_rota_joint1"
                aux_targets.append((rota_j, max(cmd_pose[rota_j], opposition_target), self._prep_step))
                for s in PARKED_SUFFIXES[mode]:
                    aux_targets.append((f"{hand}_{s}", park_rad, self._close_step))

            def _advance_aux() -> bool:
                moved = False
                for aux_j, aux_goal, aux_step in aux_targets:
                    if abs(cmd_pose[aux_j] - aux_goal) > 1e-6:
                        cmd_pose[aux_j] = _step_toward(cmd_pose[aux_j], aux_goal, aux_step)
                        moved = True
                return moved

            latched: dict[str, dict] = {}
            effort_hits: dict[str, int] = {j: 0 for j in all_closing}
            pos_windows: dict[str, deque[float]] = {
                j: deque(maxlen=self._stall_frames) for j in all_closing
            }
            dt = 1.0 / self._publish_rate
            max_steps = max(
                int(math.ceil((self._max_finger_curl - self._min_position) / self._close_step)) + 8,
                10,
            )

            # Issue the initial closing & auxiliary increment from baseline so every first-tick delta
            # strictly obeys prep_step_rad / close_step_rad.
            _advance_aux()
            for j in all_closing:
                limit = self._joint_max_curl(j)
                if cmd_pose[j] < limit - 1e-6:
                    cmd_pose[j] = min(limit, cmd_pose[j] + self._close_step)
                else:
                    latched[j] = {
                        "reason": "close_limit",
                        "contact_angle_rad": round(pos[j], 4),
                        "hold_target_rad": round(limit, 4),
                        "effort": None,
                    }
            if not self._router.publish(cmd_pose):
                error = failure("PUBLISH_FAILED", "Failed to publish initial adaptive grasp step")
                return
            last_cmd = dict(cmd_pose)
            last_new_sample_at = time.monotonic()
            close_deadline = last_new_sample_at + max(5.0, max_steps * dt * 5.0)
            processed_samples = 0

            def _aux_pending() -> bool:
                return any(abs(cmd_pose[aux_j] - aux_goal) > 1e-6 for aux_j, aux_goal, _ in aux_targets)

            while (len(latched) < len(all_closing) or _aux_pending()) and processed_samples < max_steps:
                if stop_event.wait(dt):
                    return
                now_mono = time.monotonic()
                if now_mono > close_deadline:
                    error = failure("GRASP_TIMEOUT", "Adaptive grasp exceeded closing time budget")
                    return

                live_pos, live_eff, token, err = self._read_hand_feedback(hands)
                if err is not None or live_pos is None or live_eff is None:
                    error = err
                    return

                # Do NOT append duplicate cached snapshots, double-count effort spikes, or advance
                # cmd_pose ahead of frozen feedback when no new ROS /joint_states message arrived.
                if token is None or token == last_token:
                    if now_mono - last_new_sample_at > self._feedback_timeout_s:
                        error = failure(
                            "JOINT_STATE_STALE",
                            f"No new /joint_states ROS message arrived within {self._feedback_timeout_s:g}s during grasp",
                        )
                        return
                    continue

                last_token = token
                last_new_sample_at = now_mono
                processed_samples += 1

                # Evaluate contact detectors on this genuinely new ROS /joint_states sample.
                for j in all_closing:
                    if j in latched:
                        continue
                    actual = live_pos[j]
                    commanded = cmd_pose[j]
                    traveled = commanded - start_angles[j]
                    pos_windows[j].append(actual)

                    if commanded < self._min_contact_angle or traveled < self._min_closing_travel:
                        effort_hits[j] = 0
                        continue

                    suffix = j.split("_", 1)[1]
                    eff_limit = self._contact_efforts[suffix] * effort_scale
                    eff_val = live_eff.get(j)
                    # XHand Lite closing resistance produces negative effort values.
                    if eff_val is not None and eff_val <= -eff_limit:
                        effort_hits[j] += 1
                    else:
                        effort_hits[j] = 0

                    contact_reason = None
                    if effort_hits[j] >= self._effort_confirm_frames:
                        contact_reason = "effort"
                    elif len(pos_windows[j]) >= self._stall_frames:
                        lag = commanded - actual
                        spread = max(pos_windows[j]) - min(pos_windows[j])
                        if lag >= self._stall_lag and spread <= self._stall_spread:
                            contact_reason = "position_stall"

                    if contact_reason is not None:
                        hold_target = self._clamp_joint(j, actual + preload_rad)
                        aux_targets.append((j, hold_target, self._close_step))
                        latched[j] = {
                            "reason": contact_reason,
                            "contact_angle_rad": round(actual, 4),
                            "hold_target_rad": round(hold_target, 4),
                            "effort": round(eff_val, 1) if eff_val is not None else None,
                        }

                # Advance remaining unlatched closing joints and any auxiliary opposition/park joints.
                still_moving = _advance_aux()
                for j in all_closing:
                    if j in latched:
                        continue
                    limit = self._joint_max_curl(j)
                    if cmd_pose[j] < limit - 1e-6:
                        cmd_pose[j] = min(limit, cmd_pose[j] + self._close_step)
                        still_moving = True
                    else:
                        latched[j] = {
                            "reason": "close_limit",
                            "contact_angle_rad": round(live_pos[j], 4),
                            "hold_target_rad": round(limit, 4),
                            "effort": round(live_eff[j], 1) if j in live_eff else None,
                        }

                if not self._router.publish(cmd_pose):
                    error = failure("PUBLISH_FAILED", "Failed to publish adaptive grasp step")
                    return
                last_cmd = dict(cmd_pose)

                if not still_moving and len(latched) == len(all_closing) and not _aux_pending():
                    break

            if len(latched) < len(all_closing) or _aux_pending():
                error = failure("GRASP_TIMEOUT", "Grasp targets not reached within closing step budget")
                return

            # Phase 3: latch holding pose and compute per-hand grasp verdict.
            error = self._hold_pose(hands, cmd_pose, stop_event)
            if error is not None or stop_event.is_set():
                return
            last_cmd = dict(cmd_pose)

            for hand in hands:
                h_joints = closing_map[hand]
                contacts = {
                    j: latched[j]
                    for j in h_joints
                    if j in latched and latched[j]["reason"] in ("effort", "position_stall")
                }
                thumb_j = f"{hand}_hand_thumb_bend_joint"
                finger_contacts = [j for j in contacts if j != thumb_j]
                if mode == "pinch":
                    hand_grasped = len(contacts) >= 1 and (
                        thumb_j in contacts or f"{hand}_hand_index_joint1" in contacts
                    )
                else:
                    hand_grasped = (thumb_j in contacts and len(finger_contacts) >= 1) or len(finger_contacts) >= 2
                hand_reports[hand] = {
                    "grasped": hand_grasped,
                    "contact_count": len(contacts),
                    "reason": "contact_latched" if hand_grasped else "empty_closure",
                    "joints": {j: latched.get(j) for j in h_joints},
                }

            grasped_overall = all(report["grasped"] for report in hand_reports.values())
        except Exception as exc:
            error = failure("UNEXPECTED_ERROR", f"{type(exc).__name__}: {exc}")
        finally:
            self._finalize_worker(
                stop_event=stop_event,
                hands=hands,
                action_name="grasp",
                action_id=action_id,
                last_cmd=last_cmd,
                error=error,
                extra_payload={
                    "sides": list(hands),
                    "mode": mode,
                    "tightness": tightness,
                    "grasped": grasped_overall if (error is None and not stop_event.is_set()) else False,
                    "hands": hand_reports,
                    "targets_rad": dict(last_cmd),
                },
            )

    def _finalize_worker(
        self,
        *,
        stop_event: threading.Event,
        hands: tuple[str, ...],
        action_name: str,
        action_id: str,
        last_cmd: dict[str, float],
        error: dict | None,
        extra_payload: dict,
    ) -> None:
        del last_cmd
        try:
            # Only publish a hold command on an explicit user cancel while all safety
            # and tight feedback-freshness checks still pass. If any safety or staleness
            # check failed (error is not None or err is not None), stop publishing
            # immediately and release the router lease.
            if stop_event.is_set() and error is None:
                pos, _, _, error = self._read_hand_feedback(hands)
                if error is None and pos is not None:
                    error = self._hold_pose(hands, pos)
        except Exception:
            pass
        finally:
            self._router.release(CARD)

        if error is not None:
            final_state, acp_status = "error", "error"
            payload = {"action": action_name, "error": error, **extra_payload}
        elif stop_event.is_set():
            final_state, acp_status = "cancelled", "cancelled"
            payload = {"action": action_name, **extra_payload}
        else:
            final_state, acp_status = "idle", "completed"
            payload = {"action": action_name, **extra_payload}

        with self._lock:
            self._status = {
                "state": final_state,
                "action": action_name,
                "error": error,
                "last_result": payload,
                "updated_at_ms": int(time.time() * 1000),
            }
            if self._stop_event is stop_event:
                self._stop_event = None
                self._motion_thread = None

        self._await_and_pop_gate(action_id)
        _acp_notify(action_id, acp_status, payload, CARD)

    def _signal_stop(self) -> None:
        with self._lock:
            event = self._stop_event
        if event is not None:
            event.set()

    def start(self) -> dict:
        return {"state": "ready" if self._router.status()["ros_publisher_available"] else "unavailable"}

    def stop(self) -> dict:
        self._signal_stop()
        return {"state": "idle"}

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            return {**self.start(), "safety": self._safety()}
        if action == "info":
            with self._lock:
                status = dict(self._status)
            return {"ok": True, "state": status["state"], "status": status, "safety": self._safety()}
        if action == "stop":
            return self.stop()
        if action == "cancel":
            self._signal_stop()
            return {"ok": True, "state": "cancelling"}
        if action not in ("prepare", "grasp", "release"):
            return None

        side = args.get("side", "right")
        if side not in HAND_SIDES:
            return failure("INVALID_ARGUMENT", f"side must be one of {list(HAND_SIDES)}")
        mode = args.get("mode", "cylinder")
        if mode not in GRASP_MODES:
            return failure("INVALID_ARGUMENT", f"mode must be one of {list(GRASP_MODES)}")
        tightness = args.get("tightness", "normal")
        if tightness not in TIGHTNESS_TIERS:
            return failure("INVALID_ARGUMENT", f"tightness must be one of {list(TIGHTNESS_TIERS)}")

        hands = _hands_for_side(side)
        _, _, _, preflight_err = self._read_hand_feedback(hands)
        if preflight_err is not None:
            return preflight_err

        stop_event = threading.Event()
        with self._lock:
            if self._motion_thread is not None and self._motion_thread.is_alive():
                return failure(
                    "MOTION_IN_PROGRESS",
                    "A hand_grasp action is already active; call cancel before starting another",
                )
            if not self._router.acquire(CARD):
                return failure(
                    "COMMAND_IN_PROGRESS",
                    "Another Q5 hand card currently owns the command publisher",
                    status=self._router.status(),
                )
            action_id = f"{CARD}_{action}_{uuid.uuid4().hex[:12]}"
            self._register_gate(action_id)
            self._stop_event = stop_event
            self._status = {
                "state": "running",
                "action": action,
                "side": side,
                "mode": mode,
                "tightness": tightness,
                "action_id": action_id,
                "last_result": self._status.get("last_result"),
                "updated_at_ms": int(time.time() * 1000),
            }
            if action == "prepare":
                target_fn = self._run_prepare
                worker_args = (stop_event, hands, mode, action_id)
            elif action == "release":
                target_fn = self._run_release
                worker_args = (stop_event, hands, action_id)
            else:
                target_fn = self._run_grasp
                worker_args = (stop_event, hands, mode, tightness, action_id)

            try:
                self._motion_thread = threading.Thread(
                    target=target_fn,
                    args=worker_args,
                    daemon=True,
                    name=f"q5_{CARD}",
                )
                self._motion_thread.start()
            except Exception:
                self._stop_event = None
                self._motion_thread = None
                self._router.release(CARD)
                with self._response_gates_lock:
                    self._response_gates.pop(action_id, None)
                raise

        return {
            "ok": True,
            "state": "running",
            "action": action,
            "side": side,
            "mode": mode,
            "tightness": tightness,
            "stops_by_holding_current_position": True,
            "action_id": action_id,
        }


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client, gate_http_responses=True)
