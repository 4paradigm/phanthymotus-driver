"""Panther vision_pick_and_drop: see a table with the head RGB-D camera, pick and place with one arm.

Same MCP/ACP contract as RealMan RM75's card of the same name
(``realman/rm75_6f_v/pick_place``): ``observe`` saves one stationary RGB-D
photograph with its VOP object list, ``grab_to`` / ``grab_by`` consume it for
one transfer, ``cancel`` stops. ``pick`` and ``place`` are the two halves of a
transfer, for carrying an object to another table. Panther differences are in README.md.
"""

from __future__ import annotations

import copy
import hashlib
import math
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from .geometry import displacement, positions, rotation_degrees
from .gripper import GripperCurve
from .inputs import ObservationInputs, ObservationTimeout, new_diagnostics
from .kinematics import Chain, timed
from .planning import plan_apart as plan, plan_place_apart as plan_place
from .transfer import (GraspMissed, ObjectLost, Transfer, TransferRejected, check_unchanged, joints_from_text,
                       require_body_state, still_held)


STOP_WAIT_S = 15.0
RESPONSE_WAIT_S = 2.0  # longest a completion waits for the MCP reply that carries its action_id
MOTION_ACTIONS = ("observe", "grab_to", "grab_by", "pick", "place")
# How long observe waits for the head TF to reach the photograph's capture time.
CAPTURE_TF_WAIT_S = 1.0
STILL_JOINT_RAD = math.radians(0.2)
STILL_LIFT_M = 0.001

CONFIG_PROPERTIES = {
    "joint_speed_deg_s": {
        "type": "number", "minimum": 1, "maximum": 30, "default": 5,
        "description": "本卡片最快关节速度（°/s），1～30，且不超过 arm_control.max_speed_deg_s。",
    },
    "linear_speed_mm_s": {
        "type": "number", "minimum": 5, "maximum": 100, "default": 15,
        "description": "夹爪直线下降、抬起和水平搬运的速度（mm/s），5～100。",
    },
    "ready_joints_deg": {
        "type": "string", "default": "",
        "description": "预备姿态 8 个关节角（°，英文逗号分隔，与 arm_control 同序）。夹爪离开底座、可以安全开合的抬臂姿态；"
                       "搬运先到这里再张爪，结束后回到这里合爪。为空时拒绝搬运。",
    },
    "observation_joints_deg": {
        "type": "string", "default": "",
        "description": "观察姿态 8 个关节角（°）。为空时 observe 不移动机械臂，须保证手臂不挡住桌面。",
    },
    "carry_joints_deg": {
        "type": "string", "default": "",
        "description": "携带姿态 8 个关节角（°）：pick 抓住物体后停在这里，等 place 放下。应让手和物体收在底盘轮廓内。"
                       "为空时停在预备姿态。",
    },
    "grasp_mode": {
        "type": "string", "enum": ["side", "top"], "default": "side",
        "description": "抓法。side：手指水平朝前，从物体靠机器人一侧下到物体半高、平推进去左右夹住，"
                       "放下后先水平退出再抬起；Panther 肩膀离桌面近，桌面大部分位置只能这样够到。"
                       "top：从正上方竖直下降夹取，手腕要朝下，Panther 只够得到很少位置。",
    },
    "approach_height_mm": {
        "type": "number", "minimum": 30, "maximum": 200, "default": 100,
        "description": "抓取点和放置点上方的接近/抬起高度（mm）。",
    },
    "grasp_depth_mm": {
        "type": "number", "minimum": 5, "maximum": 60, "default": 25,
        "description": "仅 top：指尖位于物体顶面以下的深度（mm）；指尖最低离桌面 10 mm。",
    },
    "squeeze_mm": {
        "type": "number", "minimum": 3, "maximum": 15, "default": 5,
        "description": "夹紧指令比测得物体宽度窄多少（mm）。越大夹得越紧；太小夹不住，也判断不出是否夹到；夹爪没有力控，不要用 close 合到底。",
    },
    "open_margin_mm": {
        "type": "number", "minimum": 5, "maximum": 40, "default": 35,
        "description": "下降前张开宽度比物体宽多少（mm），不超过全开宽度。",
    },
    "place_release_height_mm": {
        "type": "number", "minimum": 0, "maximum": 50, "default": 3,
        "description": "放置时物体底面离桌面的高度（mm），到位后张爪。",
    },
    "abort_on_missed_grasp": {
        "type": "boolean", "default": True,
        "description": "按手指停住的位置和受力判断没夹到时，原地张爪后抬起，返回预备姿态并报错，不再搬运。软物体可能被误判，可关闭；"
                       "pick 不受此项影响，没判断到夹住一律报错。",
    },
    "observe_timeout_s": {
        "type": "number", "minimum": 5, "maximum": 60, "default": 20,
        "description": "到达观察姿态后最多等多久凑齐静止的 RGB-D 和 VOP 结果（s），5～60。"
                       "超时返回 OBSERVATION_TIMEOUT 和 diagnostics（被哪类变化打断、各关节最大变化等）。",
    },
    "observe_after_transfer": {
        "type": "boolean", "default": False,
        "description": "搬运结束后是否再拍一张照片并返回新的物品列表（同 RM75）。",
    },
}


class ActionId(str):
    """An action_id the MCP runtime hands back to response_sent() once the reply is written.

    It serializes as the plain string; the class attribute is the opt-in mark
    common.vendor_runtime.marked_strings looks for."""

    __slots__ = ()
    response_mark = "vision_pick_and_drop_action"


class PickPlacePlugin:
    PREFIX = "vision_pick_and_drop"

    def __init__(self, device, driver_config, notify, inputs=None):
        self.device = device
        self._notify = notify
        self._side = driver_config.get("side", "right")
        if self._side not in ("left", "right"):
            raise ValueError("vision_pick_and_drop side must be left or right")
        prefix = "la" if self._side == "left" else "ra"
        self._joints = tuple(f"joint_{prefix}{i}" for i in range(8))
        self._base_link = driver_config.get("base_link", "body_link")
        self._tip_link = driver_config.get("tip_link", f"{self._side}_connector")
        self._tool_offset = [float(v) for v in driver_config.get("tool_offset_m", [0.012, 0.0, -0.157])]
        self._joint_zero = [math.radians(float(v)) for v in driver_config.get("joint_zero_deg", [0.0] * 8)]
        if len(self._joint_zero) != 8 or not all(abs(value) <= math.radians(10) for value in self._joint_zero):
            raise ValueError("vision_pick_and_drop joint_zero_deg needs 8 angles within 10 degrees")
        self._arm_mount = ([float(v) for v in driver_config.get("arm_mount_xyz_m", [0.0] * 3)],
                           [math.radians(float(v)) for v in driver_config.get("arm_mount_rpy_deg", [0.0] * 3)])
        if ([len(part) for part in self._arm_mount] != [3, 3]
                or not all(abs(v) <= 0.05 for v in self._arm_mount[0])
                or not all(abs(v) <= math.radians(5) for v in self._arm_mount[1])):
            raise ValueError("vision_pick_and_drop arm_mount needs 3 offsets within 50 mm and 3 angles within 5 degrees")
        self._curve = GripperCurve(driver_config.get("gripper_curve"))
        self._fingers_m = (float(driver_config.get("finger_thickness_mm", 15)) / 1000,
                           float(driver_config.get("finger_width_mm", 30)) / 1000)
        self._finger_length_m = float(driver_config.get("finger_length_mm", 40)) / 1000
        if not all(0 < value <= 0.1 for value in (*self._fingers_m, self._finger_length_m)):
            raise ValueError("vision_pick_and_drop finger size must be between 0 and 100 mm")
        topics = device.topics
        self._inputs = inputs if inputs is not None else ObservationInputs(
            lambda: device.camera_info("rgb"),
            own_topics=(topics["camera_color"]["topic"], topics["camera_depth"]["topic"]))
        self._config_properties = copy.deepcopy(CONFIG_PROPERTIES)
        for name in ("ready_joints_deg", "observation_joints_deg", "carry_joints_deg", "grasp_mode"):
            if driver_config.get(name):
                self._config_properties[name]["default"] = str(driver_config[name])
        self._config = {name: prop["default"] for name, prop in self._config_properties.items()}
        self._validate_config(self._config)
        self._config_lock = threading.RLock()
        self._active = None
        self._starting = None
        self._stopping = False
        self._last_result = None
        self._responses = {}  # action_id -> set once the MCP reply carrying it was written
        self._observation = None
        self._held = None  # what a pick left in the gripper: its plan entry, grasp reading and size
        self._chain_cache = (None, None)

    # ── configuration ──────────────────────────────────────────────────────
    def _limits_deg(self):
        """The limits planning will use (bundled and live URDF), or bundled ones before the live URDF arrives."""
        try:
            limits = self.device.arm_limits(self._side)
        except RuntimeError:
            return self.device.schema_joint_limits_deg() or {}
        return {name: (math.degrees(low), math.degrees(high)) for name, (low, high) in limits.items()}

    def _validate_config(self, config):
        limits = self._limits_deg()
        for name, value in config.items():
            prop = self._config_properties[name]
            if "enum" in prop:
                if value not in prop["enum"]:
                    raise ValueError(f"{name} must be one of {', '.join(prop['enum'])}")
                continue
            if prop["type"] == "string":
                if not isinstance(value, str):
                    raise ValueError(f"{name} must be a string of eight joint angles")
                if value.strip():
                    angles = joints_from_text(value, self._joints)
                    for joint, angle in zip(self._joints, angles):
                        low, high = limits.get(joint, (-math.inf, math.inf))
                        if not low <= math.degrees(angle) <= high:
                            raise ValueError(f"{name}: {joint} must be within [{low:.1f}, {high:.1f}] deg")
                continue
            if prop["type"] == "boolean":
                if type(value) is not bool:
                    raise ValueError(f"{name} must be a boolean")
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name} must be a finite number")
            if not prop["minimum"] <= value <= prop["maximum"]:
                raise ValueError(f"{name} must be within [{prop['minimum']}, {prop['maximum']}]")
            config[name] = float(value)

    # ── MCP declaration ─────────────────────────────────────────────────────
    def get_tools(self):
        hand = "右" if self._side == "right" else "左"
        transfer_guidance = (
            "使用最近一次成功观察的照片和检测坐标：首次先 observe，从 result.objects 选取目标；"
            "若上次搬运返回 observation.ok=true，也可使用 result.observation.objects。"
            "position[0]/position[1] 分别为 X/Y；目标缺失或位置不明时不猜测。每张照片仅供一次搬运，首次下发设备命令即消费。"
            "每次调用须显式传 confirm_motion=true；返回 state=running 和 action_id 后等待框架 ACP 终态，无需轮询或重复下发。"
            f"卡片用{hand}臂抓取：先抬到预备姿态再张爪，按深度测得的物体宽度张开，"
            "夹到比物体窄 squeeze_mm 的位置（夹爪没有力控），抬起后搬运、放下、张爪，回预备姿态合爪。"
            "默认 grasp_mode=side：手指水平朝前，从物体靠机器人一侧在半高处平推进去夹取，物体须高出桌面约 27 mm 以上（随手指宽度）；"
            "grasp_mode=top：从正上方竖直下降夹取，物体须高出桌面至少 15 mm。"
            "物体夹持宽度须小于夹爪全开宽度减 10 mm，且与周围物体分开；放置区域须是照片里可见的空桌面。"
            "抓放全部关节路径在动作前算好，够不到或放置处被占时直接拒绝、不运动。"
            "rotation_deg 是可选的放置时夹爪绕竖直轴旋转角（°），正值俯视顺时针；常规搬运省略。"
            "ACP status=completed 且 result.ok=true 表示动作链完成；grasp 给出手指停住位置及是否判断夹到。"
            "code=GRASP_NOT_DETECTED 表示手指合过了物体宽度，已抬起张爪返回，需重新 observe。"
            "code=GRIPPER_FEEDBACK_UNAVAILABLE 表示读不到夹爪位置、无法确认是否夹到，未搬运。"
            "失败时检查 stage、holding_object_possible、release_completed、recovery_required；"
            "recovery_required=true 时需人工确认并处理夹爪中的物体，不要直接从头重试。"
            "底盘或升降在拍照后移动过，搬运会被拒绝，需重新 observe。")
        properties = {name: {"type": "number", "minimum": -1, "maximum": 1, "description": description}
                      for name, description in (
                          ("start_point_x", "抓取中心在最新观察照片中的归一化 X 坐标 [-1,1]：左边缘 -1、中心 0、右边缘 +1。可直接使用该照片的 VOP position[0]。"),
                          ("start_point_y", "抓取中心在最新观察照片中的归一化 Y 坐标 [-1,1]：上边缘 -1、中心 0、下边缘 +1。可直接使用该照片的 VOP position[1]。"),
                          ("target_point_x", "grab_to、place 放置位置在最新观察照片中的归一化 X 坐标 [-1,1]，与 start_point_x 相同约定。"),
                          ("target_point_y", "grab_to、place 放置位置在最新观察照片中的归一化 Y 坐标 [-1,1]，与 start_point_y 相同约定。"))}
        properties.update({
            "delta_x": {"type": "number", "description": "grab_by 沿桌面向照片右方平移的距离（mm），负值向左，0 不左右移动。不是像素。"},
            "delta_y": {"type": "number", "description": "grab_by 沿桌面向照片下方（靠近机器人）平移的距离（mm），负值向照片上方（远离机器人）。不是升降。"},
            "rotation_deg": {"type": "number", "minimum": -180, "maximum": 180, "default": 0,
                             "description": "可选：放置时夹爪绕竖直轴旋转（°），俯视正值顺时针。常规搬运省略。"},
            "confirm_motion": {"type": "boolean", "const": True,
                               "description": "每次 observe、grab_to、grab_by、pick、place 请求必须显式为 true，确认执行本次机械臂动作；取消无需此参数。"},
        })
        schema = action_schema({
            "observe": (["confirm_motion"], (
                "观察桌面并获得一次可用于抓放的 RGB-D 观察。每次须显式传 confirm_motion=true。"
                "配置了 observation_joints_deg 时先把机械臂移到观察姿态；为空时不移动机械臂。"
                "头部、手臂和升降静止后在内存保留一份 RGB-D 快照并返回物品列表，不操作夹爪。"
                "返回 state=running 和 action_id 后等待 ACP 通知；结果含 observation_id、objects、count，"
                "position[0]/position[1] 可直接填搬运 start_point_x/start_point_y；count=0 时不猜测。"
                "前提：camera_color、camera_depth 已启动并连入本卡片，VOP 订阅同一 RGB 并把物品列表连入本卡片。"
                "读不到新鲜的升降或底盘里程计时不拍照，返回 code=BODY_STATE_UNAVAILABLE。")),
            "grab_to": (["start_point_x", "start_point_y", "target_point_x", "target_point_y", "rotation_deg", "confirm_motion"], (
                "指定目标点：把物体放到照片中的指定位置（可见的空桌面，或够大的平整物体顶面）。"
                "(start_point_x,start_point_y) 为抓取物体中心，(target_point_x,target_point_y) 为放置点，"
                "均为同一张最新照片的归一化坐标 [-1,1]。放在另一物体旁边时选择旁边空位，不能用参照物中心。"
                + transfer_guidance)),
            "grab_by": (["start_point_x", "start_point_y", "delta_x", "delta_y", "rotation_deg", "confirm_motion"], (
                "指定距离（mm）：把物体沿照片方向在桌面上平移。delta_x 向右为正，delta_y 向照片下方（靠近机器人）为正；"
                "两项都要填写，1 cm=10 mm；两项都为 0 时须给出非零 rotation_deg。"
                + transfer_guidance)),
            "pick": (["start_point_x", "start_point_y", "confirm_motion"], (
                "只抓不放：抓起物体，收到携带姿态并一直夹着，用于带到另一张桌子。同一张桌子上移动用 grab_to 或 grab_by。"
                "(start_point_x,start_point_y) 为物体中心，取自最近一次 observe 的照片，每张照片只用一次；仅支持 grasp_mode=side。"
                "completed 且 holding=true 表示已夹住，此后可以移动底盘；到新位置后先 observe，再用 place 放下。"
                "拿着期间不要用其他卡片动这只手臂或夹爪。code=GRASP_NOT_DETECTED 表示没夹到，已张爪返回；"
                "code=OBJECT_LOST 表示收回途中掉落。")),
            "place": (["target_point_x", "target_point_y", "confirm_motion"], (
                "只放不抓：把 pick 拿着的物体放到最新照片中的目标点（桌面空处，或够大的平整物体顶面），再退出并回到预备姿态。"
                "必须先在当前位置重新 observe；拿着物体时 observe 不移动手臂。"
                "code=NOT_HOLDING 表示没有 pick 留下的物体；code=OBJECT_LOST 表示途中掉了，手臂不动；"
                "code=REJECTED 表示目标点放不下或够不到，物体仍夹着，可换目标点或挪动底盘后重新 observe 再试。")),
            "cancel": ([], "中止当前动作，无需 confirm_motion。停止后不继续抓放或返回，不自动松爪；"
                           "等待 ACP 终态并检查 holding_object_possible、recovery_required，先安全处理再开始新任务。"),
        }, properties)
        schema["allOf"] = [{"if": {"properties": {"action": {"enum": list(MOTION_ACTIONS)}}},
                            "then": {"required": ["confirm_motion"]}}]
        schema["x-completion"] = {"actions": list(MOTION_ACTIONS)}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "cancel"},
                             "on_interrupt_all": {"action": "cancel"}}
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["arm_r", "hand_r"] if self._side == "right" else ["arm_l", "hand_l"]
        definition = tool(self.PREFIX, "actuator", (
            f"用头部 RGB-D 相机观察桌面，用{hand}臂抓取并搬运一个物体（默认手指水平从侧面抓，grasp_mode=top 时从正上方抓）。先 observe 获取物品列表；"
            "放到照片中的位置用 grab_to，沿照片方向移动指定毫米用 grab_by；要带到别处时用 pick 抓住、到位后重新 observe 再用 place 放下。位置用中心归一化坐标 [-1,1]，"
            "可直接使用返回的 VOP position。每次运动传 confirm_motion=true，收到 action_id 后等待 ACP 终态。"
            "物体大小和夹爪朝向由深度测得；够不到、放置处被占或底盘/升降移动过时在运动前拒绝。"
            "失败时检查 holding_object_possible、recovery_required，持物待处理时不要从头重复。"),
            schema, topic_in=self._inputs.topics())
        definition["configSchema"] = {"type": "object", "properties": copy.deepcopy(self._config_properties),
                                      "additionalProperties": False}
        return [definition]

    # ── lifecycle ───────────────────────────────────────────────────────────
    def start(self, args=None):
        with self._config_lock:
            if self._active is not None or self._starting is not None or self._stopping:
                return {"state": "error", "message": "Card is busy; wait before rebinding inputs"}
            cancel = threading.Event()
            self._starting = cancel
            before = self._inputs.identity()
        try:
            self._inputs.start(args, cancel=cancel)
        except Exception as exc:
            return {"state": "idle"} if cancel.is_set() else {"state": "error", "message": str(exc)}
        finally:
            with self._config_lock:
                if before != self._inputs.identity():
                    self._observation = None
                self._starting = None
        return {"state": "idle"} if cancel.is_set() else self.dispatch("info", {})

    def stop(self):
        with self._config_lock:
            if self._stopping:
                return {"state": "stopping"}
            self._stopping = True
            if self._starting is not None:
                self._starting.set()
            self._observation = None
        try:
            self._cancel()
            with self._config_lock:
                active = self._active
            # A running segment ends within a few seconds of the cancel; do not hang the shutdown on it.
            finished = active is None or active["done"].wait(STOP_WAIT_S)
            self._inputs.stop()
            return {"state": "idle" if finished else "stopping"}
        finally:
            with self._config_lock:
                self._stopping = False

    def _cancel(self):
        with self._config_lock:
            active = self._active
            if active is None:
                return {"state": "idle"}
            if active.get("finished"):
                return {"state": "completed"}
            active["cancel"].set()
            self._observation = None
            return {"state": "stopping"}

    def _invalidate_changed_source(self):
        if (self._observation is not None
                and self._observation["result"].get("input_identity") != self._inputs.identity()):
            self._observation = None

    # ── actions ─────────────────────────────────────────────────────────────
    def _execute(self, action, args):
        if args.get("confirm_motion") is not True:
            return {"state": "error", "code": "CONFIRMATION_REQUIRED",
                    "message": "confirm_motion must be true for every movement request"}
        with self._config_lock:
            if self._starting is not None or self._stopping:
                return {"state": "error", "message": "Card inputs are starting or stopping"}
            self._invalidate_changed_source()
            if self._active is None and action != "observe" and self._observation is None:
                return {"state": "error", "code": "OBSERVATION_REQUIRED", "observation_required": True,
                        "message": "Run observe and obtain new detections before transferring. "
                                   "No usable photograph is available; each photograph permits only one transfer."}
            if self._active is not None:
                return {"state": "error", "message": "Another vision_pick_and_drop action is active"}
            refusal = self._holding_refusal(action)
            if refusal is not None:
                return refusal
            if action != "observe" and not self._config["ready_joints_deg"].strip():
                return {"state": "error", "code": "CONFIG_REQUIRED",
                        "message": "Configure ready_joints_deg (a raised pose where the gripper can open clear of the base) first"}
            try:
                active = {"config": dict(self._config), "cancel": threading.Event(), "done": threading.Event(),
                          "action_id": f"{self.PREFIX}_{action}_{uuid4().hex}", "action": action,
                          "tool": args.get("_tool_name", self.PREFIX), "motion_sent": False}
                if action != "observe":
                    if action in ("grab_to", "grab_by"):
                        active["rotation_deg"] = rotation_degrees(args)
                    if action == "pick":
                        active["positions"] = positions(args, ("start_point_x", "start_point_y"))
                    elif action == "place":
                        active["positions"] = positions(args, ("target_point_x", "target_point_y"))
                    elif action == "grab_by":
                        active["positions"] = positions(args, ("start_point_x", "start_point_y"))
                        active["displacement_mm"] = displacement(args, active["rotation_deg"])
                    else:
                        active["positions"] = positions(args)
                    active["observation"] = self._observation
                self._active = active
                self._responses[active["action_id"]] = threading.Event()
                threading.Thread(target=self._run_action, args=(active,),
                                 name=active["action_id"], daemon=True).start()
                if action == "observe":
                    self._observation = None
            except Exception as exc:
                self._active = None
                self._responses.pop(active["action_id"], None)
                return {"state": "error", "message": str(exc)}
        return {"state": "running", "action_id": ActionId(active["action_id"])}

    def _holding_refusal(self, action):
        """Why ``action`` does not fit what the gripper holds, or None."""
        if action == "place":
            return None if self._held is not None else {
                "state": "error", "code": "NOT_HOLDING",
                "message": "Nothing is held from an earlier pick; use pick first, or grab_to for a transfer"}
        if action == "observe" or self._held is None:
            return None
        # A gripper opened by hand or by another card no longer holds the object.
        if still_held(self.device, self._side, self._held["grasp"]) is False:
            self._held = None
            return None
        return {"state": "error", "code": "HOLDING_OBJECT", "holding": self._holding(),
                "message": "The gripper still holds the object of an earlier pick (or its feedback is missing); "
                           "place it first"}

    def _holding(self):
        """What is held, for replies: size, since when, and whether the fingers still feel it."""
        held = self._held
        if held is None:
            return None
        return {**held["object"], "picked_at": held["picked_at"],
                "still_held": still_held(self.device, self._side, held["grasp"], samples=1)}

    def response_sent(self, action_id):
        """MCP response hook: the caller now knows action_id, so its completion may be posted."""
        with self._config_lock:
            event = self._responses.get(action_id)
        if event is not None:
            event.set()

    def _run_action(self, active):
        try:
            terminal = (self._run_observe(active) if active["action"] == "observe"
                        else self._run_transfer(active))
        except Exception as exc:
            terminal = self._finish(active, *self._failure(active, exc))
        # Agent Core drops completions for action ids it has not registered yet, and
        # a quick failure can beat the reply; an older runtime never calls response_sent.
        with self._config_lock:
            response = self._responses.get(active["action_id"])
        if response is not None and not response.wait(RESPONSE_WAIT_S):
            print(f"[vision_pick_and_drop] {active['action_id']} response_sent not seen after "
                  f"{RESPONSE_WAIT_S:g} s; posting completion anyway", flush=True)
        with self._config_lock:
            self._responses.pop(active["action_id"], None)
        try:
            self._notify(active["action_id"], terminal["state"],
                         {**terminal["result"], "observation_required": terminal["observation_required"]},
                         active["tool"])
            terminal["callback"] = "sent"
        except Exception as exc:
            terminal["callback"] = "failed"
            terminal["callback_error"] = str(exc)

    def _failure(self, active, exc):
        result = {"ok": False, "message": str(exc)}
        if isinstance(exc, TransferRejected):
            result["code"] = "REJECTED"
        elif isinstance(exc, GraspMissed):
            result["code"] = "GRASP_NOT_DETECTED"
        elif isinstance(exc, ObservationTimeout):
            result["code"] = "OBSERVATION_TIMEOUT"
            result["diagnostics"] = copy.deepcopy(exc.diagnostics)
        elif isinstance(getattr(exc, "code", None), str):
            result["code"] = exc.code  # e.g. ARM_CONTROLLER_FAULT from the device
        return "cancelled" if active["cancel"].is_set() else "error", result

    def _finish(self, active, status, result):
        with self._config_lock:
            terminal = {"state": status, "result": result, "action_id": active["action_id"],
                        "callback": "pending", "observation_required": self._observation is None}
            self._last_result = terminal
            self._active = None
            active["done"].set()
        return terminal

    def _chain(self):
        urdf = self.device.live_robot_description()
        if not urdf:
            raise RuntimeError("Live /robot_description is required for arm kinematics")
        digest = hashlib.sha256(urdf.encode()).hexdigest()
        cached_digest, chain = self._chain_cache
        if cached_digest != digest:
            chain = Chain(urdf, self._base_link, self._tip_link, self._joints, self._tool_offset,
                          self._joint_zero, self._arm_mount)
            self._chain_cache = (digest, chain)
        return chain

    def _arm_vector(self):
        joints = self.device.joint_positions()
        return [joints[name] for name in self._joints]

    def _lift(self):
        state = self.device.lifting_state()
        values = state.get("position") or []
        if not state.get("fresh") or not values or values[0] is None:
            return None
        return float(values[0])

    def _run_transfer(self, active):
        config = active["config"]
        observation = active["observation"]
        claim = transfer = None
        action = active["action"]
        moving = action in ("grab_to", "grab_by")
        observe_after = moving and config["observe_after_transfer"]
        try:
            active["stage"] = "checking"
            check_unchanged(observation, self._lift(), self.device.odom_pose())
            chain = self._chain()
            limits = self.device.arm_limits(self._side)
            ready = joints_from_text(config["ready_joints_deg"], self._joints)
            held = self._held
            hand = {"side": self._side, "fingers_m": self._fingers_m, "finger_length_m": self._finger_length_m}
            arguments = (observation, config, chain, limits, self._arm_vector(), ready, self._curve)
            if action == "place":
                self._require_held(held)
                planned = plan_place(*arguments, selected=active["positions"], held=held["plan"], **hand)
            elif action == "pick":
                carry = joints_from_text(config["carry_joints_deg"].strip() or config["ready_joints_deg"], self._joints)
                planned = plan(*arguments, selected=active["positions"], carry_q=carry, **hand)
            else:
                planned = plan(*arguments, selected=active["positions"], rotation_deg=active["rotation_deg"],
                               displacement_mm=active.get("displacement_mm"), **hand)
            claim = self.device.claim_arm(self._side, self.PREFIX)
            # Planning and the controller switch take time: the plan is in the photograph's body
            # frame, so check again that the base and lift have not moved since.
            check_unchanged(observation, self._lift(), self.device.odom_pose())
            with self._config_lock:
                if active["cancel"].is_set():
                    raise RuntimeError("Action cancelled")
                # Moving the scene consumes the photograph; a rejected plan does not.
                self._observation = None
                active["motion_sent"] = True

            def stage(name):
                active["stage"] = name

            transfer = Transfer(self.device, claim, self._side, planned, active["cancel"], stage, config)
            result = (transfer.run() if moving else transfer.run_pick() if action == "pick"
                      else transfer.run_place(held["grasp"]))
            result.update(observation_id=observation["result"]["observation_id"], recovery_required=False)
            if moving:
                result.update(return_completed=True, observe_after_transfer=observe_after,
                              observation={"skipped": True, "reason": "disabled"})
            if observe_after:
                active["stage"] = "observing"
                result["observation"] = self._observe(active, claim)
            with self._config_lock:
                active["finished"] = True
            status = "completed"
        except Exception as exc:
            status, result = self._failure(active, exc)
            progress = transfer.progress() if transfer is not None else {}
            result.update(progress)
            result["stage"] = active.get("stage", "checking")
            if not active["motion_sent"]:
                result["observation_unchanged"] = True
            result["recovery_required"] = bool(progress.get("holding_object_possible"))
            if moving:
                result.update(transfer_completed=bool(transfer and transfer.release_completed
                                                      and transfer.current_stage in ("returning", "stow_close")),
                              return_completed=bool(transfer and transfer.current_stage == "stow_close"),
                              observe_after_transfer=observe_after)
            if result["recovery_required"]:
                result["recovery_message"] = ("动作已停止，夹爪中可能仍有物体。请人工确认并安全处理，"
                                              "勿直接重新观察或从头重复搬运。")
        finally:
            restore_error = self._release(claim)
        if not moving:
            self._note_held(action, transfer)
            result["holding"] = self._held is not None
        if claim is not None:
            status = self._restored(status, result, restore_error)
        return self._finish(active, status, result)

    def _require_held(self, held):
        """Refuse a place, with the arm still, unless the fingers feel the object now."""
        feels = still_held(self.device, self._side, held["grasp"])
        if feels is None:
            raise TransferRejected("No fresh gripper feedback; whether the object is still held is unknown")
        if not feels:
            with self._config_lock:
                self._held = None
            raise ObjectLost("The object picked earlier is no longer between the fingers; the arm did not move")

    def _note_held(self, action, transfer):
        """Remember what a pick left in the gripper, also one interrupted after the grasp was felt."""
        if transfer is None:
            return
        with self._config_lock:
            if action == "place":
                if not transfer.holding_object_possible:
                    self._held = None
            elif transfer.holding_object_possible and transfer.grasp and transfer.grasp["detected"]:
                measured = transfer.measured()
                self._held = {"plan": transfer.plan["held"], "grasp": transfer.grasp, "picked_at": time.time(),
                              "object": {name: measured[name] for name in (
                                  "object_width_mm", "object_length_mm", "object_height_mm")}}

    def _run_observe(self, active):
        claim = None
        # A held object is not carried off to another pose for a photograph.
        active["pose"] = "" if self._held is not None else active["config"]["observation_joints_deg"].strip()
        try:
            if active["pose"]:
                claim = self.device.claim_arm(self._side, self.PREFIX)
            result = self._observe(active, claim)
            status = "completed"
        except Exception as exc:
            status, result = self._failure(active, exc)
        finally:
            restore_error = self._release(claim)
        if claim is not None:
            status = self._restored(status, result, restore_error)
        return self._finish(active, status, result)

    def _release(self, claim):
        """Hand the arm back to its previous controllers; return the error text if that failed."""
        if claim is None:
            return None
        try:
            self.device.release_arm(claim)
        except Exception as exc:
            error = f"{type(exc).__name__}: {str(exc)[:200]}"
            print(f"[vision_pick_and_drop] controller restore failed: {error!r}", flush=True)
            return error
        return None

    def _restored(self, status, result, error):
        """A controller left in trajectory mode makes the whole action an error."""
        result["controllers_restored"] = error is None
        if error is None:
            return status
        result.update(ok=False, restore_error=error)
        if status == "completed":
            result.update(code="CONTROLLER_RESTORE_FAILED",
                          message=("动作已完成，但手臂控制器未能切回原模式，手臂动作已被锁住。"
                                   "请人工检查控制器后执行 arm_control recover，再重新 observe。"))
        with self._config_lock:
            # The next motion must start from a fresh observe once the controllers are sorted out.
            self._observation = None
        return "error"

    def _still_state(self):
        joints = self.device.joint_positions()
        watched = list(self._joints) + [name for name in ("joint_head0", "joint_head1") if name in joints]
        return {name: joints[name] for name in watched}, self._lift()

    def _observe(self, active, claim):
        config = active["config"]
        cancel = active["cancel"]
        observation_id = f"{self.PREFIX}_observe_{uuid4().hex}"
        require_body_state(self._lift(), self.device.odom_pose())  # fail before moving the arm
        pose = active.get("pose", config["observation_joints_deg"].strip())
        if pose:
            target = joints_from_text(pose, self._joints)
            times = timed([target], self._arm_vector(), max_joint_speed=math.radians(config["joint_speed_deg_s"]))
            with self._config_lock:
                if cancel.is_set():
                    raise RuntimeError("Action cancelled")
                active["motion_sent"] = True
            self.device.follow_arm_trajectory(claim, [list(map(float, target))], times, cancel)
        started = time.time()
        deadline = started + float(config["observe_timeout_s"])
        diagnostics = new_diagnostics()
        while True:
            readiness = self._inputs.info()
            if readiness["state"] == "error":
                raise RuntimeError(readiness["error"])
            if readiness["fresh"]:
                break
            if time.time() > deadline:
                diagnostics["inputs_missing"] = list(readiness.get("missing", []))
                raise ObservationTimeout("Observation inputs did not become fresh in time: "
                                         + ", ".join(readiness.get("missing", [])), diagnostics)
            if cancel.wait(0.1):
                raise RuntimeError("Action cancelled")
        reference = [self._still_state()]
        largest = diagnostics["largest_motion"]

        def note(name, change, unit):
            if change > largest.get(name, {}).get("change", 0):
                largest[name] = {"change": round(change, 3), "unit": unit}

        def still():
            joints, lift = self._still_state()
            before_joints, before_lift = reference[0]
            moved = joints.keys() != before_joints.keys() or (lift is None) != (before_lift is None)
            for name in joints.keys() & before_joints.keys():
                change = abs(joints[name] - before_joints[name])
                note(name, math.degrees(change), "deg")
                moved = moved or change > STILL_JOINT_RAD
            if lift is not None and before_lift is not None:
                note("lift", abs(lift - before_lift) * 1000, "mm")
                moved = moved or abs(lift - before_lift) > STILL_LIFT_M
            if moved:
                reference[0] = (joints, lift)
                diagnostics["window_restarts"]["robot_moved"] += 1
                return False
            state = self._inputs.info()
            if state["state"] == "error":
                raise RuntimeError(state.get("error") or "Observation input stopped")
            if not state["fresh"]:
                diagnostics["window_restarts"]["inputs_not_fresh"] += 1
            return state["fresh"]

        photo = self._inputs.snapshot(time.time() + 0.15, cancel, still,
                                      deadline=deadline, diagnostics=diagnostics)
        # TF is on the ROS timeline, and the head TF reaches the driver after the image.
        camera, source = self.device.camera_transform(self._base_link, photo["frame_id"],
                                                      photo["rgb_header_stamp_ns"], wait_s=CAPTURE_TF_WAIT_S)
        joints, lift = reference[0]
        odom = self.device.odom_pose()
        require_body_state(lift, odom)
        metadata = {key: value for key, value in photo.items() if key not in ("jpeg", "depth_zlib")}
        metadata.update(observation_id=observation_id, camera_pose=[list(map(float, row)) for row in camera],
                        camera_pose_source=source, camera_pose_frame=self._base_link,
                        lift_position_m=lift, odom_pose=odom, joints=joints,
                        depth_encoding="zlib/uint16-le", depth_aligned_to="color")
        result = {"ok": True, "media_type": "photo", "observation_id": observation_id,
                  "captured_at": photo["captured_at"], "width": photo["width"], "height": photo["height"],
                  "objects": photo.get("objects", []), "count": len(photo.get("objects", [])),
                  "objects_timestamp": photo.get("objects_timestamp"),
                  "input_identity": photo.get("input_identity", self._inputs.identity()),
                  "camera_pose_source": source, "arm_side": self._side,
                  "synchronization": photo.get("synchronization", {})}
        observation = copy.deepcopy({"result": result, "metadata": metadata,
                                     "jpeg": bytes(photo["jpeg"]), "depth_zlib": bytes(photo["depth_zlib"])})
        with self._config_lock:
            if cancel.is_set():
                raise RuntimeError("Action cancelled")
            self._observation = observation
            active["finished"] = True
        return copy.deepcopy(result)

    def dispatch(self, action, args):
        if action == "config":
            updates = {key: value for key, value in args.items() if key not in ("_tool_name", "instance_id")}
            if updates.keys() - self._config_properties.keys():
                return {"ok": False, "code": "INVALID_CONFIG", "message": "Unknown vision_pick_and_drop configuration field"}
            with self._config_lock:
                if self._active is not None:
                    return {"ok": False, "code": "ACTION_IN_PROGRESS", "message": "Wait for the current action to finish before configuring"}
                config = {**self._config, **updates}
                try:
                    self._validate_config(config)
                except (ValueError, OverflowError) as exc:
                    return {"ok": False, "code": "INVALID_CONFIG", "message": str(exc)}
                if config != self._config:
                    self._observation = None
                self._config = config
                return {"ok": True, **config}
        if action == "start":
            return self.start(args)
        if action == "stop":
            return self.stop()
        if action == "cancel":
            return self._cancel()
        if action == "info":
            with self._config_lock:
                self._invalidate_changed_source()
                return {"state": "running" if self._active else "ready",
                        "arm_side": self._side,
                        "topic_in": self._inputs.topics(), "inputs": self._inputs.info(),
                        "ready_pose_configured": bool(self._config["ready_joints_deg"].strip()),
                        "observation_required": self._observation is None,
                        "holding": self._holding(),
                        "last_result": copy.deepcopy(self._last_result),
                        "observation": copy.deepcopy(self._observation["result"] if self._observation else None)}
        if action in MOTION_ACTIONS:
            return self._execute(action, args)
        return None
