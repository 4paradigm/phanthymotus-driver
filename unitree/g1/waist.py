"""G1 23 自由度转腰。rt/arm_sdk 的同一权重同时接管腰和双臂。"""
import math
import threading
import time
from collections import Counter
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool

if __package__:
    from . import arm_sdk
    from .arm_stream import MOTOR_IDS
    from .sdk_adapter import FeedbackSubscriber
else:
    import arm_sdk
    from arm_stream import MOTOR_IDS
    from sdk_adapter import FeedbackSubscriber


YAW = arm_sdk.WAIST_MOTOR_IDS["yaw"]
DRIVEN = (YAW, *MOTOR_IDS)
ABSENT = (13, 14, 20, 21, 27, 28)
# 真机自测（2026-12-25，上海 G1，提交 d91d506，12 次接管，左右均到 145°，峰值 0.6 rad/s）：
# 指令与实测最大相差 1.73°；机身最大倾斜 1.8°；双臂最大偏移 1.16°；
# 到位稳定 0.3 秒后，实测与目标最多差 0.36°。
# URDF ±150°，两端各留 5° 余量；左右 145° 与 0.6 rad/s 已在真机跑过，0.6 沿用 Q1，属保守取值而非硬件极限。
MAX_YAW_DEG = 145
MAX_SPEED_RAD_S = 0.6
MIN_DURATION_S, DEFAULT_DURATION_S, MAX_DURATION_S = 0.5, 1.5, 10
DEFAULT_HOLD_S, MAX_HOLD_S = 1, 10
# 估计值，自测中没有误触发。
FRESH_S = 0.1
START_SPEED_RAD_S = 0.1
# 启动 8° 为估计值；转动中 25° 与 loco_relative_move 的 tilt_threshold_deg 一致，未做倾倒实测。
START_TILT_DEG = 8
RUN_TILT_DEG = 25
# 估计值：10° 约为实测最大偏差 1.73° 的 6 倍，真机未做受阻试验；回程放宽到 20° 给已受阻的腰留退回余量。
BLOCKED_DEG = 10
RETURN_BLOCKED_DEG = 20
RATE_HZ = 100
# 沿用 Q1，实测稳定 0.3 秒后残差最多 0.36°。
SETTLE_S = 0.3
# 估计值，实测双臂最大偏移 1.16°。
TAKEOVER_S = 2
# 估计值。
FAULT_FADE_DEG_S = 15
# 推算：145° 限速回正 6.6 秒 + 稳定 0.3 秒 + 交还 2 秒 = 8.9 秒，故障渐退最长 145/15 = 9.7 秒，再留余量。
# 实测保持 145° 时 docker stop 整个驱动用 12.5 秒，因此部署需要 30 秒宽限期。
SHUTDOWN_S = 12
RECOVERY = ("腰和双臂可能仍由 arm_sdk 控制，请先扶稳或吊住机器人，再用遥控器切到阻尼，"
            "确认安全后重新站起并恢复常规运控 500，再用 start 重新启用腰部卡")
BUSY = "上一条指令仍在执行"

BODY_RESOURCES = ("base", "waist", "arm_l", "arm_r")
DEFAULT_ALLOWED = frozenset({"stop", "stop_move", "pause", "info", "status"})
# teleop_control 和 g1_teaching 声明了 arm_l、arm_r，但共用同一套双臂认领，
# 占用期间已由 ArmStreamExecutor 的 legacy_busy 拒绝；其余 record_start、inspect、
# ui、preview、check 等操作不动身体，豁免以保持其既有行为。
EXEMPT_TOOLS = frozenset({"teleop_control", "g1_teaching"})

ACTIONS = {
    "turn": (["yaw_deg", "hold_s", "duration_s", "keep", "confirm"],
             "转腰到目标角度，keep 为 false 时保持 hold_s 秒后回到起始角度并交还控制权，"
             "keep 为 true 时到位后一直保持；保持中再发 turn 按相对角度转动，省略 keep 会继续保持，显式 false 则到位后回正交还"),
    "center": ([], "从保持姿态回到起始角度并交还控制权"),
    "stop_move": ([], "停止腰部转动并回正"),
    "status": ([], "查看腰部转动状态"),
    "info": ([], "查看腰部指令状态"),
    "start": ([], "启用腰部卡"),
    "stop": ([], "停用腰部卡，若当前任务属于本卡则取消"),
}
NUMBERS = {
    "yaw_deg": (-MAX_YAW_DEG, MAX_YAW_DEG, 0, "转腰目标角度（°，相对正直站立，正值向左、负值向右）"),
    "hold_s": (0, MAX_HOLD_S, DEFAULT_HOLD_S, "到位后保持时长（秒），为 0 时实测角度可能仍在变化"),
    "duration_s": (MIN_DURATION_S, MAX_DURATION_S, DEFAULT_DURATION_S,
                   "单程过渡时长（秒），只能放慢，角度大时按限速自动延长"),
}

_LIFECYCLE = {"start", "stop", "info"}
_STREAM = {"stop", "pause", "info"}
_SPATIAL = _LIFECYCLE | {"list_tags", "stop_mapping", "pause_nav", "stop_nav"}
# arm、switch_mode 等没有声明 x-resource，且各卡的读取和停止动作名不同，仍需显式白名单。
ALLOWED = {
    "loco": _LIFECYCLE | {"stop_move", "get_fsm_id", "get_fsm_mode", "get_balance_mode",
                          "get_swing_height", "get_stand_height", "get_phase"},
    "switch_mode": _LIFECYCLE | {"get_current_mode"},
    "switch_mode_expert": _LIFECYCLE,
    "loco_servo": _STREAM,
    "loco_relative_move": _LIFECYCLE | {"stop_move"},
    "controlled_spatial": _SPATIAL | {"list_maps"},
    "spatial": _SPATIAL,
    "arm": _LIFECYCLE | {"list", "finish_status"},
    "servo": _STREAM,
    "servo_eef": _STREAM,
}


def turn_parameters(args, held):
    if args.get("confirm") is not True:
        raise ValueError("腰部转动需要显式传入布尔值 confirm=true，请先确认机器人周围无障碍，未发送任何指令")
    values = {}
    for key, (low, high, default, _) in NUMBERS.items():
        value = args.get(key, default)
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key} 应在 {low} 到 {high} 之间")
        values[key] = float(value)
    if held is None and not values["yaw_deg"]:
        raise ValueError("请填写非零角度 yaw_deg")
    if held is not None:
        total = round(held + values["yaw_deg"], 6)
        if abs(total) > MAX_YAW_DEG:
            raise ValueError(f"保持中的 turn 按相对角度转动，累计为 {total:g}°，超出 ±{MAX_YAW_DEG}°，腰部保持当前姿态")
        values["yaw_deg"] = total
    keep = args.get("keep", held is not None)
    if type(keep) is not bool:
        raise ValueError("keep 应为布尔值 true 或 false")
    values["keep"] = keep
    return values


def transition_time(start, target, requested):
    distance = abs(target - start)
    return max(requested, math.pi / 2 * distance / MAX_SPEED_RAD_S) if distance else 0.0


class Fault(RuntimeError):
    def __init__(self, kind, message, *, immediate=False):
        super().__init__(message)
        self.kind = kind
        self.immediate = immediate


def fresh(sample):
    return sample is not None and 0 <= time.monotonic_ns() - sample.sampled_ns <= FRESH_S * 1e9


def body_fault(sample, fsm, yaw=None, *, starting=False, limit=BLOCKED_DEG):
    """所有依赖反馈的帧共用此检查。返回同一帧的关节，避免检查后换样。"""
    try:
        if (not 0 <= time.time() - fsm["ts"] <= FRESH_S or
                not all(math.isfinite(fsm[k]) for k in ("fsm_id", "fsm_mode"))):
            raise ValueError
    except (KeyError, TypeError, ValueError):
        raise Fault("stale", "FSM 反馈过期或无效，请检查运控连接并确认机器人站稳")
    mode = fsm["fsm_id"]
    if mode != 500:
        raise Fault("mode", f"当前 FSM {mode}，请用遥控器切到常规运控 500 并站稳", immediate=0 <= mode <= 4)
    try:
        if not fresh(sample):
            raise ValueError
        msg = sample.message
        motors = msg.motor_state
        roll, pitch, _ = msg.imu_state.rpy
        if not (math.isfinite(roll) and math.isfinite(pitch)
                and all(math.isfinite(motors[i].q) and math.isfinite(motors[i].dq) for i in DRIVEN)
                and all(math.isfinite(motors[i].mode) for i in (*DRIVEN, *ABSENT))):
            raise ValueError
    except (AttributeError, IndexError, TypeError, ValueError):
        raise Fault("stale", "LowState 关节或姿态反馈过期或无效，请检查连接并确认机器人站稳")
    tilt = START_TILT_DEG if starting else RUN_TILT_DEG
    if max(abs(roll), abs(pitch)) > math.radians(tilt):
        raise Fault("down", f"机身倾斜超过 {tilt}°，请扶稳机器人并恢复直立")
    if starting:
        if fsm["fsm_mode"] != 0:
            raise Fault("mode", "运控尚未静止，请等 fsm_mode 回到 0")
        if any(motors[i].mode for i in ABSENT) or any(not motors[i].mode for i in DRIVEN):
            raise Fault("model", "仅支持 23 自由度 G1，请核对腰和双臂关节是否使能")
        if any(abs(motors[i].dq) > START_SPEED_RAD_S for i in DRIVEN):
            raise Fault("moving", "腰或双臂仍在运动，请等机器人站稳")
    if yaw is not None and abs(motors[YAW].q - yaw) > math.radians(limit):
        raise Fault("blocked", f"转腰受阻，实测与指令相差超过 {limit}°，请清除障碍并确认机器人站稳")
    return motors


def measurement(sample, stopped=False):
    try:
        if fresh(sample) and math.isfinite(sample.message.motor_state[YAW].q):
            return {"measured_yaw_deg": round(math.degrees(sample.message.motor_state[YAW].q), 2)}
    except (AttributeError, IndexError, TypeError):
        pass
    return {"measured_yaw_deg": None, "measurement_note":
            ("停止时" if stopped else "") + "关节状态过期或不完整，未能读到实测角度"}


def report(ident, result, retries=2):
    status = {"completed": "completed", "stopped": "cancelled", "failed": "error"}[result["state"]]
    threading.Thread(target=acp_notify, args=(ident, status, result),
                     kwargs=dict(tool="waist", verify_ack=True, retries=retries), daemon=False).start()


class WaistPlugin:
    PREFIX = "waist"
    # turn 在自己的慢检查之后才进入 dispatch_base，只有 stop_move 由 bundle 直接走底盘路由。
    BASE_ACTIONS = frozenset({"stop_move"})

    def __init__(self, low_state, get_fsm, base_available, loco,
                 arm=None, servos=(), point=None):
        self.low_state, self.get_fsm = low_state, get_fsm
        self.base_available, self.loco = base_available, loco
        self.arm = arm
        self.servos = tuple(servos)
        self.point = point
        self.lock = threading.Lock()
        self.peers = Counter()
        self.enabled = False
        self.job = None
        self.state = {"state": "idle", "busy": False}
        self.awaiting_reply = {}

    def get_tool(self):
        props = {k: dict(type="number", minimum=lo, maximum=hi, default=default, description=label)
                 for k, (lo, hi, default, label) in NUMBERS.items()}
        props["keep"] = dict(type="boolean", default=False,
                             description="到位后一直保持不回正，保持中再发 turn 按相对角度转动"
                                         "（省略 keep 会继续保持，显式 false 则到位后回正交还），用 center 回正")
        props["confirm"] = dict(type="boolean", description="确认现场条件后必须显式传 true，腰部和双臂会动")
        schema = action_schema(ACTIONS, props)
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": ["turn"]}}, "required": ["action"]},
            "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}},
        }]
        schema["x-is-dangerous"] = True
        schema["x-resource"] = list(BODY_RESOURCES)
        schema["x-completion"] = {"actions": ["turn", "center"], "timeout": 120}
        schema["x-hooks"] = {k: {"action": "stop_move"} for k in ("on_interrupt_motion", "on_interrupt_all")}
        return tool(self.PREFIX, "actuator", "G1 腰部转动，双臂保持原位。默认停用，需先 start。"
                    "keep 为 true 时一直保持，期间可按相对角度继续转动（省略 keep 继续保持，显式 false 到位后回正交还），center 回正。", schema)

    def start(self):
        pass

    def occupies_body(self):
        return self.state["busy"] and not (self.job and self.job.released)

    @property
    def busy(self):
        with self.lock:
            return self.occupies_body()

    @classmethod
    def conflicts(cls, tool_def, action, args):
        name = tool_def.get("name", "")
        if name == cls.PREFIX or tool_def.get("type") != "actuator" or name in EXEMPT_TOOLS:
            return False
        if action == "switch_mode":
            return args.get("mode") not in ("emergency_stop", "get_current_mode")
        if action == "emergency_stop":
            return False
        if name == "switch_mode_expert" and action == "switch_mode_expert":
            # 显式传 0（零力矩）或 1（阻尼）属于急停入口，缺省或其他模式仍拒绝。
            raw = args.get("fsm_id")
            if type(raw) not in (int, str):
                return True
            try:
                return int(raw) not in (0, 1)
            except ValueError:
                return True
        if name in ALLOWED:
            return action not in ALLOWED[name]
        resource = (tool_def.get("inputSchema") or {}).get("x-resource")
        if isinstance(resource, str):
            resources = (resource,)
        elif isinstance(resource, (list, tuple, set, frozenset)):
            resources = resource
        else:
            resources = ()
        if not any(r in BODY_RESOURCES for r in resources):
            return False
        return action not in DEFAULT_ALLOWED

    def enter_peer(self, name):
        with self.lock:
            if self.occupies_body():
                if self.job is None:
                    return self.state["message"]
                if self.state["state"] == "held":
                    return "腰部保持中，请先用 waist 的 center 回正"
                return "腰部正在转动，请等待完成或用 waist 的 stop_move 停止"
            self.peers[name] += 1

    def leave_peer(self, name):
        with self.lock:
            self.peers[name] -= 1
            if not self.peers[name]:
                del self.peers[name]

    def cancel(self, disable=False):
        with self.lock:
            if disable:
                self.enabled = False
            if self.job:
                self.job.cancel.set()
                self.state["state"] = "stopping"
                return dict(self.state)

    def stop(self):
        with self.lock:
            self.enabled = False
            job = self.job
            if not job:
                return
            job.deadline = time.monotonic() + SHUTDOWN_S
            job.cancel.set()
        if job.worker:
            job.worker.join(max(0, job.deadline + .5 - time.monotonic()))
            if job.worker.is_alive():
                job.finish("驱动关闭超时，请检查机器人状态")

    def dispatch(self, action, args):
        if action == "turn":
            return self.turn(args)
        if action == "stop_move":
            # 空闲时的 stop_move 也要停底盘，通过 loco 的公开接口停止。
            return self.cancel() or self.loco.stop_base()
        if action == "stop":
            self.cancel(disable=True)
            return {"state": "idle"}
        with self.lock:
            if action in ("status", "info", self.PREFIX):
                return dict(self.state)
            if action == "start":
                if self.job is None and self.state["busy"]:
                    # 30 次真机交接录像：权重 > 0 后 0.1 s 内 fsm_mode 变 1，归零后 0.1 s 内变回 0，故 fsm_mode=0 说明 arm_sdk 已交还。
                    try:
                        body_fault(self.low_state.snapshot(), self.get_fsm(), starting=True)
                    except Exception as exc:
                        self.enabled = False
                        reason = str(exc) or type(exc).__name__
                        return {**self.state, "error": f"{reason}。{RECOVERY}"}
                    self.state = {"state": "idle", "busy": False}
                self.enabled = True
                return {"state": "ready"}
            if action == "center":
                job = self.job
                if not job or not self.state.get("held"):
                    return {**self.state, "accepted": False,
                            "message": "腰部没有处于保持状态，无需回正。转动中的腰部请用 stop_move 停止并回正"}
                if job.cancel.is_set():
                    return {**self.state, "error": "腰部正在回正"}
                ident = "g1_center_" + uuid4().hex
                self.awaiting_reply[ident] = None
                job.center = ident
                job.cancel.set()
                self.state.update(state="stopping", action="center")
                return {**self.state, "accepted": True, "action_id": ident}

    def turn(self, args):
        with self.lock:
            if self.job is None and self.state["busy"]:
                return {**self.state, "error": self.state["message"]}
            if not self.enabled:
                return {"error": "腰部卡已停用", "state": "idle"}
            if self.peers:
                return {"error": f"{next(iter(self.peers))} 正在占用身体，请等待完成"}
            relative = self.job is not None
            if self.state["busy"] and self.state["state"] != "held":
                return {**self.state, "error": BUSY}
            try:
                params = turn_parameters(args, self.state.get("target_yaw_deg") if relative else None)
            except ValueError as exc:
                return {**self.state, "accepted": False, "error": str(exc)}
            if not relative:
                # 先占位再查遥操。先到的 claim 会出现在 status，后到的由 legacy_busy 拒绝。
                self.job = WaistController(self)
                self.state = {"state": "preparing", "busy": True, "action": "turn_waist"}
            job = self.job
        try:
            if not relative:
                self.check_owners()
                job.observe_publishers()
                if not job.cancel.is_set():
                    self.loco.pause_streaming()
            if self.point:
                return self.point.dispatch_base(job, "turn", params)
            return job.dispatch("turn", params)
        except Exception as exc:
            return {"error": f"转腰准备失败，请检查运控和双臂状态。{exc}", "accepted": False}
        finally:
            with self.lock:
                if self.job is job and job.worker is None:
                    self.job = None
                    self.state = {"state": "idle", "busy": False}

    def check_owners(self):
        if self.arm is not None:
            if self.arm.occupies_arms():
                raise ValueError("遥操、示教或手臂手势占用双臂，请先结束控制。手势完成后请用 arm release 交还")
            # 提前核对接口，避免启动线程后再于 prepare 阶段发现缺失。
            self.arm.observes_arm_sdk()
        for servo in self.servos:
            name = servo.PREFIX
            if servo.occupies_arms():
                raise ValueError(f"{name} 正在占用双臂，请先 stop")
        if self.point is not None and (self.point.busy or self.point.faulted):
            raise ValueError("loco_relative_move 正在运行或未确认停止，请先 stop_move")
        if (self.base_available() or {}).get("available") is not True:
            raise ValueError("底盘未空闲，请先停止 loco 或导航")

    def queue_report(self, ident, result):
        if ident in self.awaiting_reply:
            self.awaiting_reply[ident] = dict(result)
            return False
        return True

    def response_sent(self, action_id):
        # 只保证终态在回复写出之后发送；Core 解析回复后才登记 action_id，仍有毫秒级间隔，靠顺序减小而非消除。
        if not isinstance(action_id, str) or not action_id:
            return
        with self.lock:
            if action_id not in self.awaiting_reply:
                return
            result = self.awaiting_reply.pop(action_id)
        if result is not None:
            report(action_id, result)


class Stopped(Exception):
    pass


class WaistController:
    """一次接管只有一个写线程，保持中的相对指令也交给它执行。"""

    def __init__(self, card):
        self.card = card
        self.cancel = threading.Event()
        self.deadline = None
        self.worker = self.pending = self.center = self.queued = None
        self.channel = None
        self.weight = 0.0
        self.owned = False
        self.released = False
        self.yaw = self.origin = None
        self.limit = BLOCKED_DEG
        self.next_tick = None
        self.fields = {}

    def dispatch(self, action, params):
        card = self.card
        with card.lock:
            if card.job is not self or self.worker and card.state["state"] != "held":
                return {"error": BUSY}
            ident = "g1_waist_" + uuid4().hex
            self.fields = dict(target_yaw_deg=params["yaw_deg"], transition_completed=False)
            if self.worker:
                card.awaiting_reply[ident] = None
                self.pending = ident
                self.queued = params
                card.state.update(state="turning", **self.fields)
            else:
                worker = threading.Thread(target=self.run, args=(params,), daemon=True)
                card.awaiting_reply[ident] = None
                self.pending = ident
                self.worker = worker
                try:
                    worker.start()
                except Exception:
                    self.worker = None
                    self.pending = None
                    card.awaiting_reply.pop(ident, None)
                    raise
            return {**card.state, "accepted": True, "action_id": ident}

    def check(self, starting=False):
        return body_fault(self.card.low_state.snapshot(), self.card.get_fsm(),
                          None if starting else self.yaw, starting=starting, limit=self.limit)

    def observe_publishers(self):
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_

        self.check(starting=True)
        sub = FeedbackSubscriber(arm_sdk.ARM_SDK_TOPIC, LowCmd_)
        try:
            sub.Init()
            end = time.monotonic() + .5
            while not self.cancel.is_set():
                self.check(starting=True)
                remaining = end - time.monotonic()
                if remaining <= 0:
                    break
                msg = sub.Read(timeout=min(.01, remaining))
                if msg and msg.motor_cmd[arm_sdk.WEIGHT_MOTOR_ID].q != 0:
                    raise ValueError(f"{arm_sdk.ARM_SDK_TOPIC} 有其他发布者占用，请先交还控制权")
        finally:
            sub.Close()

    def phase(self, name):
        with self.card.lock:
            if self.card.job is not self:
                return
            self.card.state.update(state=name, **self.fields)
            if name in ("returning", "releasing"):
                self.card.state.pop("held", None)

    def prepare(self):
        if self.cancel.is_set():
            raise Stopped
        self.channel = arm_sdk.ArmSdkChannel(grippers=False, waist=True, driven_waist_names=("yaw",),
                                             driven_arm_ids=MOTOR_IDS, low_state=self.card.low_state)
        self.channel.open()
        # SDK 无匹配时一次睡 0.1 s，分段等待才能检查停止和反馈。
        end = time.monotonic() + 1
        attempts = 0
        while attempts < 10 and time.monotonic() < end:
            if self.cancel.is_set():
                raise Stopped
            motors = self.check(starting=True)
            if (self.card.arm is not None and self.card.arm.observes_arm_sdk()
                    and self.channel.subscriber_count < 2):
                time.sleep(min(1 / RATE_HZ, max(0., end - time.monotonic())))
                continue
            self.arms = tuple(motors[i].q for i in MOTOR_IDS)
            self.origin = self.yaw = motors[YAW].q
            if self.cancel.is_set():
                raise Stopped
            attempts += 1
            if self.channel.publish_servo_position(self.arms, waist=(0, 0, self.yaw), weight=0., timeout=.1) is True:
                self.next_tick = time.monotonic() + 1 / RATE_HZ
                return
            if self.cancel.is_set():
                raise Stopped
        raise Fault("write", f"{arm_sdk.ARM_SDK_TOPIC} 首帧未匹配订阅者或写入失败，请检查运控连接")

    def wait_tick(self):
        due = self.next_tick
        if self.deadline is not None:
            due = min(due, self.deadline)
        time.sleep(max(0, due - time.monotonic()))
        if self.deadline is not None and time.monotonic() >= self.deadline:
            raise Fault("timeout", "已到驱动关闭时限，请确认机器人状态", immediate=True)

    def write(self, yaw, weight):
        # 写入异常时不能假设机器人没有收到非零权重。
        self.owned = self.owned or weight > 0
        try:
            ok = self.channel.publish_servo_position(self.arms, waist=(0, 0, yaw), weight=weight)
        except Exception as exc:
            raise Fault("write", f"腰部指令写入失败，请检查运控连接。{exc}") from exc
        finally:
            now = time.monotonic()
            self.next_tick += 1 / RATE_HZ
            if self.next_tick <= now:
                self.next_tick = now + 1 / RATE_HZ
        if ok is not True:
            raise Fault("write", "腰部指令写入失败，请检查运控连接")
        self.yaw, self.weight, self.owned = yaw, weight, bool(weight)

    def tick(self, yaw, weight=1., *, stoppable=True):
        self.wait_tick()
        self.check()
        if stoppable and self.cancel.is_set():
            raise Stopped
        self.write(yaw, weight)

    def ease(self, target, span, stoppable=True):
        start = self.yaw
        steps = math.ceil(span * RATE_HZ)
        for step in range(1, steps + 1):
            ratio = .5 - .5 * math.cos(math.pi * step / steps)
            self.tick(target if step == steps else start + (target - start) * ratio, stoppable=stoppable)

    def hold(self, seconds, stoppable=True):
        for _ in range(math.ceil(seconds * RATE_HZ)):
            self.tick(self.yaw, stoppable=stoppable)

    def keep_held(self):
        card = self.card
        with card.lock:
            if self.cancel.is_set():
                raise Stopped
            card.state.update(state="held", held=True, **self.fields)
            result = {**card.state, "state": "completed", "busy": False}
            ident, self.pending = self.pending, None
            send = card.queue_report(ident, result)
        if send:
            report(ident, result)
        while not self.cancel.is_set():
            with card.lock:
                if self.queued:
                    params, self.queued = self.queued, None
                    return params
            self.tick(self.yaw)
            with card.lock:
                card.state.update(measurement(card.low_state.snapshot()))
        raise Stopped

    def move(self, params):
        self.phase("taking_over")
        steps = TAKEOVER_S * RATE_HZ
        for step in range(1, steps + 1):
            self.tick(self.origin, (step / steps) ** 2)
        while True:
            target = math.radians(params["yaw_deg"])
            span = transition_time(self.yaw, target, params["duration_s"])
            self.fields["transition_s"] = round(span, 3)
            self.phase("turning")
            self.ease(target, span)
            self.fields["transition_completed"] = True
            self.phase("holding")
            self.hold(SETTLE_S if params["keep"] else params["hold_s"])
            self.fields.update(measurement(self.card.low_state.snapshot()))
            if not params["keep"]:
                return params
            params = self.keep_held()

    def return_to(self, duration):
        if self.yaw == self.origin:
            return
        self.phase("returning")
        while True:
            fast = self.cancel.is_set() or self.limit == RETURN_BLOCKED_DEG
            span = transition_time(self.yaw, self.origin, 0 if fast else duration)
            try:
                self.ease(self.origin, span, stoppable=not fast)
                break
            except Stopped:
                self.fields.update(measurement(self.card.low_state.snapshot(), stopped=True))
                continue
        self.hold(SETTLE_S, stoppable=False)

    def fade(self, seconds, *, blind=False):
        weight = self.weight
        if self.deadline is not None:
            seconds = min(seconds, max(0, self.deadline - time.monotonic()))
        steps = math.ceil(seconds * RATE_HZ)
        for step in range(1, steps + 1):
            value = weight * (1 - step / steps)
            if not blind:
                self.tick(self.yaw, value, stoppable=False)
            else:
                self.wait_tick()
                # 无反馈也能完成交还，但途中收到急停仍要立即归零。
                try:
                    self.check()
                except Fault as exc:
                    if exc.immediate:
                        raise
                try:
                    self.write(self.yaw, value)
                except Fault:
                    # 部分写入失败也要继续尝试更低权重。
                    continue

    def release(self, fault):
        self.phase("releasing")
        try:
            if not fault:
                try:
                    self.fade(self.weight * arm_sdk.HANDBACK_S)
                except Fault as exc:
                    fault = exc
            if fault and not fault.immediate and self.owned:
                seconds = max(arm_sdk.HANDBACK_S, abs(math.degrees(self.yaw)) / FAULT_FADE_DEG_S)
                self.fade(seconds, blind=True)
        except Fault as exc:
            fault = fault or exc
        finally:
            for step in range(5):
                if step or not (fault and fault.immediate):
                    try:
                        self.wait_tick()
                    except Fault:
                        pass  # 关闭期限已到，仍要写零权重。
                try:
                    self.write(self.yaw, 0.)
                except Fault as exc:
                    fault = fault or exc
        return fault

    def run(self, params):
        fault = None
        try:
            self.prepare()
            try:
                params = self.move(params)
            except Stopped:
                self.fields.update(measurement(self.card.low_state.snapshot(), stopped=True))
            self.return_to(params["duration_s"])
        except Stopped:
            pass
        except Fault as exc:
            fault = exc
            self.fields.update(measurement(self.card.low_state.snapshot(), self.cancel.is_set()))
            if exc.kind == "blocked":
                self.limit = RETURN_BLOCKED_DEG
                try:
                    self.return_to(0)
                except Fault as second:
                    fault = Fault(second.kind, f"{exc}。{second}", immediate=second.immediate)
        except Exception as exc:
            fault = Fault("write", f"腰部控制失败，请检查运控连接。{exc}")
        finally:
            try:
                if self.next_tick is not None:
                    # 受阻后若已回正，仍按正常反馈检查交还。
                    normal = fault and fault.kind == "blocked" and self.yaw == self.origin
                    failure = self.release(None if normal else fault)
                    fault = failure or fault
                if self.channel:
                    self.channel.close()
                if self.next_tick is not None and not self.owned and not fault:
                    with self.card.lock:
                        self.released = True
                    end = time.monotonic() + 2
                    while self.deadline is None and time.monotonic() < end:
                        if self.card.get_fsm().get("fsm_mode") == 0:
                            break
                        time.sleep(1 / RATE_HZ)
            except Exception as exc:
                fault = fault or Fault("write", f"交还失败，请检查运控连接。{exc}")
            self.finish(str(fault) if fault else None)

    def finish(self, error):
        card = self.card
        ready = []
        with card.lock:
            if card.job is not self:
                return
            retries = 0 if self.deadline is not None else 2
            if self.owned:
                error = f"{error}。{RECOVERY}" if error else RECOVERY
                print(f"[waist] {error}", flush=True)
            stopped = self.cancel.is_set()
            if "measured_yaw_deg" not in self.fields:
                self.fields.update(measurement(card.low_state.snapshot(), stopped))
            if stopped and not error and self.fields["measured_yaw_deg"] is not None:
                self.fields["measurement_note"] = ("回正前" if self.center else "停止时") + "的实测角度，随后已回正到起始姿态"
            result = dict(self.fields, busy=self.owned, action="turn_waist",
                          state="failed" if error else "stopped" if stopped else "completed")
            if error:
                result["message"] = error
            card.job = None
            card.state = result
            if self.center:
                card.state = dict(result, action="center")
                if not error:
                    card.state.update(state="completed", centered=True)
            final = card.state
            if self.pending and card.queue_report(self.pending, result):
                ready.append((self.pending, result))
            if self.center and card.queue_report(self.center, final):
                ready.append((self.center, final))
        for ident, payload in ready:
            report(ident, payload, retries=retries)
