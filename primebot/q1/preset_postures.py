"""Q1 factory motions: upper-body gestures, whole-body routines and basic postures.

The SDK requests run in the vendor link process (vendor_link.py). A motion is
reported to Core as finished only when /aima/mc/common/state shows it finished:
the motion player back to IDLE after playing, or the controller settled in the
requested mode. An SDK acknowledgement is only "accepted".
"""
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool


STATUS_TIMEOUT_S = 2.5
REQUEST_TIMEOUT_S = 25
STOP_TIMEOUT_S = 10

# Q1 SDK v1.1.8.0 and the official Q1 interface manual; not the shared T1 enums.
PRESETS = {
    "wave": (3004, "挥手"),
    "beckon": (3001, "招手"),
    "handshake": (3002, "握手"),
    "bump_fists": (3003, "碰拳"),
    "show_happiness": (3005, "开心"),
    "make_heart": (3007, "双手比心"),
    "cheer": (3008, "加油"),
    "stretch": (3010, "伸懒腰"),
    "speak_a": (3012, "讲话动作 A"),
    "speak_b": (3013, "讲话动作 B"),
    "speak_c": (3014, "讲话动作 C"),
    "hug": (3018, "拥抱"),
    "refuse": (3021, "拒绝"),
    "dance_a": (3046, "上肢舞蹈 A"),
    "dance_b": (3047, "上肢舞蹈 B"),
    "dance_c": (3048, "上肢舞蹈 C"),
}
MOTIONS = {
    "intro_pose7": ("INTRO_POSE7", "亮相动作 7"),
    "boxing": ("BOXING", "拳击"),
    "dance_locking": ("DANCE_LOCKING", "街舞·锁舞"),
    "dance_mj": ("DANCE_MJ", "星际滑步"),
    "dance_go": ("DANCE_GO", "跃动时刻"),
    "happy_pick": ("HAPPY_PICK", "元气蹦蹦"),
    "dance_q": ("DANCE_Q", "奇妙节拍"),
    "show_enter": ("SHOW_ENTER", "闪亮登场"),
    "show_return": ("SHOW_RETURN", "潇洒退场"),
    "run_jump": ("RUN_JUMP", "欢乐巡游"),
    "siuzhuan": ("SIUZHUAN", "进球狂欢"),
    "dream_fly": ("DREAM_FLY", "梦羽轻扬"),
    "dance_babyq": ("DANCE_BABYQ", "星际萌芽"),
    "taiji": ("TAIJI", "行云太极"),
    "explosive_gunfire": ("EXPLOSIVE_GUNFIRE", "爆裂节拍"),
    "xinbaodao": ("XINBAODAO", "新宝岛"),
}
STANDING_MODES = {1002, 1005, 1012}
MIMIC_MODES = {1003, 1018}
BASIC_POSTURES = {
    "lie_face_up": (1010, "仰面躺下"),
    "lie_face_down": (1009, "趴下／俯卧"),
    "stand_up": (1007, "自主站起"),
    "store_default": (1001, "折叠收储"),
}
MODE_NAMES = {1002: "BIPED_WALK_RUN", 1005: "BIPED_WHOLE_BODY_CTRL", 1014: "BIPED_CUSTOM_UPPER",
              **{number: name.upper() for name, (number, _) in BASIC_POSTURES.items()}}
REPLAY_SWITCH_TARGETS = {1002, 1014}
REPLAY_SWITCH_SOURCE_MODES = STANDING_MODES | {1014}
MODE_BY_NAME = {name: number for number, name in MODE_NAMES.items()}


def _mode_id(info):
    value = info.get("value")
    if value in MODE_NAMES:
        return value
    if value == 0:
        return MODE_BY_NAME.get(info.get("description"), 0)
    return value
BASIC_DESCRIPTIONS = {
    "lie_face_up": "仰面躺下（1010）。从稳定站立姿态执行，确认身后和全身落地范围平坦、无障碍。",
    "lie_face_down": "趴下／俯卧（1009）。从稳定站立姿态执行，确认身前和全身落地范围平坦、无障碍。",
    "stand_up": "自主站起（1007）。从地面姿态执行，确认起身范围无障碍；具体姿态和切换条件由官方运控判断。",
    "store_default": "折叠收储（1001）。会改变全身姿态，确认周围及落地范围无障碍；具体起始姿态由官方运控判断。",
}


class PresetController:
    """One bounded command; a successful RPC never implies physical completion."""

    def __init__(self, transport, progress=lambda _: None):
        self.transport = transport
        self.progress = progress
        self.sent = {"mode_request_sent": False, "motion_request_sent": False}

    def _issue(self, method, *args):
        self.transport.check()
        field = "mode_request_sent" if method == "set_mode" else "motion_request_sent"
        self.sent[field] = True  # A lost reply must never lead to an automatic retry.
        self.progress(dict(self.sent))
        reply = getattr(self.transport, method)(*args)
        # PresetMotion may acknowledge with RUNNING, and may also reject with
        # RUNNING + nonzero header.code. Both fields must be checked.
        accepted_states = {1} if method == "set_mode" else {1, 400}
        if reply["code"] != 0 or reply["state"] not in accepted_states:
            return {"state": "rejected", "accepted": False, "response": reply,
                    "message": "机器人拒绝请求，请查看返回码和 reason；不自动重试"}
        return None

    @staticmethod
    def _stable(info, *, require_rpc=True, allow_fallen=False):
        age = info.get("telemetry_age_s")
        if (info.get("native_fresh") is not True or age is None or not 0 <= age <= .5
                or info.get("state_consistent") is False
                or (require_rpc and info.get("state_consistent") is not True)):
            raise ValueError("缺少新鲜且一致的实时运控数据，不能授权动作")
        if info["status"] != 100 or not info["switch_ready"]:
            raise ValueError("运控正在切换或尚未就绪，未发送动作")
        flags = ("is_lifted", "is_moving") if allow_fallen else ("is_fallen", "is_lifted", "is_moving")
        if any(info.get(key) is not False for key in flags):
            raise ValueError("运控报告倒地、被提起、移动中或对应状态未知，未发送动作")

    @classmethod
    def _standing_guard(cls, info, posture, *, require_rpc=True, modes=STANDING_MODES):
        cls._stable(info, require_rpc=require_rpc)
        if info["value"] not in modes:
            raise ValueError("当前模式不支持站立互动／舞蹈，请先通过官方方式调整")
        if (posture.get("upright") is not True or posture.get("age_s") is None
                or not 0 <= posture["age_s"] <= .5):
            raise ValueError("姿态数据缺失、过期或不满足直立条件")

    def execute(self, action):
        try:
            return {**self._execute(action), **self.sent}
        except Exception as exc:
            if action == "info":
                return {"state": "unavailable", "current_action": None,
                        "services": self.transport.services(), "message": f"机身状态暂不可用：{exc}", **self.sent}
            return {"state": "unknown" if any(self.sent.values()) else "rejected",
                    "accepted": None if any(self.sent.values()) else False, "execution_confirmed": False,
                    "message": str(exc), **self.sent}

    def _execute(self, action):
        if action not in (*PRESETS, *MOTIONS, *BASIC_POSTURES, "stop_motion", "info"):
            raise ValueError("未知出厂动作")
        t = self.transport
        if action == "stop_motion":
            return self._stop_motion()
        if action in BASIC_POSTURES:
            return self._basic_posture(action)
        info, posture = self._query_posture()
        if action == "info":
            standing = posture["upright"]
            reasons = []
            try:
                self._standing_guard(info, posture)
                ready = True
            except ValueError as exc:
                ready = False
                reasons.append(str(exc))
            if standing is None:
                reasons.append("姿态数据缺失或过期，无法判断直立状态")
            elif not standing:
                reasons.append("姿态数据未满足直立条件")
            if info["value"] not in STANDING_MODES:
                reasons.append("当前模式不支持直接播放动作")
            if info["status"] != 100 or not info["switch_ready"]:
                reasons.append("运控未报告切换就绪")
            if any(info.get(k) for k in ("is_fallen", "is_lifted", "is_moving")):
                reasons.append("运控报告摔倒、被提起或仍在移动")
            basic_readiness = {}
            for name in BASIC_POSTURES:
                try:
                    self._basic_guard(name, info, posture)
                    basic_readiness[name] = {"can_request": True,
                                             "message": "本地前置条件满足，最终由官方运控判定是否接受"}
                except ValueError as exc:
                    basic_readiness[name] = {"can_request": False, "message": str(exc)}
            return {"state": "ready" if ready else "not_ready", "current_action": info,
                    "standing": standing, "posture": posture, "services": t.services(),
                    "basic_action_readiness": basic_readiness,
                    "message": "状态查询，不发送运动指令" if ready else
                               "；".join(reasons) + "；基础姿态动作请查看 basic_action_readiness"}
        self._stable(info)
        mode = info["value"]
        self._standing_guard(info, posture)
        target = 1005 if action in PRESETS else 1002
        if mode != target:
            failure = self._issue("set_mode", target)
            if failure:
                return failure
            self._wait_mode(target, mode)
        # Recheck immediately before the actual motion, including after a mode change.
        info, posture = self._query_posture()
        self._standing_guard(info, posture)
        if info["value"] != target:
            raise ValueError("动作前模式或机身朝向已变化，取消后续指令")
        if action in PRESETS:
            failure = self._issue("preset", PRESETS[action][0], False)
        else:
            failure = self._issue("motion", MOTIONS[action][0])
        return failure or self._accepted(action, t.last_response)

    def _stop_motion(self):
        """Interrupt the running motion. Deliberately not gated on stillness:
        a dance in progress reports is_moving, and that is what we stop.
        Not an emergency stop; the firmware may still refuse."""
        mode = self.transport.query()["value"]
        if mode == 1005:
            # DEFAULT_POS with interrupt ends the upper-body animation.
            failure = self._issue("preset", 0, True)
        elif mode in MIMIC_MODES:
            # A whole-body routine runs in a mimic mode; leaving it ends the routine.
            failure = self._issue("set_mode", 1002)
        elif mode in {1002, 1012}:
            return {"state": "idle", "message": "当前是走跑模式，没有可打断的出厂动作"}
        else:
            raise ValueError("当前模式不支持打断；请使用官方急停或遥控器")
        return failure or {**self._accepted("stop_motion", self.transport.last_response),
                           "message": "已请求打断当前动作；不是急停"}

    @classmethod
    def _basic_guard(cls, action, info, posture, *, require_rpc=True):
        # Recovery from the ground must not inherit the standing-only guard.
        # A fresh native state is required to distinguish being lifted/moving
        # from lying on the ground. The firmware owns its transition matrix.
        cls._stable(info, require_rpc=require_rpc, allow_fallen=True)
        if info["value"] == 2:
            raise ValueError("当前处于阻尼保护模式，请先使用官方方式处理；本卡不自动解除保护")
        if info.get("is_lifted") is not False or info.get("is_moving") is not False:
            raise ValueError("运控报告被提起、仍在移动或状态未知，未发送基础姿态动作")
        if (posture["upright"] is None or posture.get("age_s") is None
                or not 0 <= posture["age_s"] <= .5):
            raise ValueError("缺少新鲜有效的机身朝向，未发送基础姿态动作")
        if action in {"lie_face_up", "lie_face_down"}:
            if (info["value"] not in STANDING_MODES or not posture["upright"]
                    or info.get("is_fallen") is not False):
                raise ValueError("躺下／趴下需要先稳定站立并处于走跑、全身控制或越障模式")
        elif action == "stand_up" and posture["upright"]:
            raise ValueError("机身已处于直立朝向，无需发送地面起身动作；请确认实际姿态")
        # For stand_up/store_default, is_fallen may be true on the ground.
        # Submit only the explicitly selected action; never force PASSIVE or
        # DAMPING, and never manufacture a recovery sequence in the driver.

    def _query_posture(self):
        info = self.transport.query()
        checked = time.monotonic()
        posture = self.transport.posture()
        if info.get("telemetry_age_s") is not None:
            info = {**info, "telemetry_age_s": info["telemetry_age_s"] + time.monotonic() - checked}
        return info, posture

    def _basic_posture(self, action):
        t = self.transport
        info, posture = self._query_posture()
        self._basic_guard(action, info, posture)
        target = BASIC_POSTURES[action][0]
        if info["value"] == target:
            return {"state": "idle", "action": action, "execution_confirmed": False,
                    "current_action": info, "message": "已处于该运控模式，未重复发送；不代表物理动作完成"}
        failure = self._issue("set_mode", target)
        if failure:
            return {**failure, "action": action, "target_action": target}
        return {**self._accepted(action, t.last_response), "target_action": target,
                "previous_action": info, "starting_posture": posture,
                "message": "官方运控已接受基础姿态请求；切换到目标模式后才算完成。"
                           "请求不会自动重发，也不会自动切换到被动或阻尼模式。"}

    def switch_replay_mode(self, target):
        try:
            return {**self._switch_replay_mode(target), **self.sent}
        except Exception as exc:
            return {"state": "unknown" if any(self.sent.values()) else "rejected",
                    "accepted": None if any(self.sent.values()) else False, "execution_confirmed": False,
                    "message": str(exc), **self.sent}

    def _switch_replay_mode(self, target):
        if target not in REPLAY_SWITCH_TARGETS:
            raise ValueError("不支持的目标运控模式")
        info, posture = self._query_posture()
        current = _mode_id(info)
        self._standing_guard({**info, "value": current}, posture, modes=REPLAY_SWITCH_SOURCE_MODES)
        if current == target:
            return {"state": "ready", "accepted": True, "already_in_mode": True,
                    "mode": MODE_NAMES[target], "mode_value": target,
                    "current_action": info, "execution_confirmed": True,
                    "message": f"已处于 {MODE_NAMES[target]} 模式，无需切换"}
        if target == 1014 and current == 1012:
            raise ValueError("当前处于越障模式，请先切换至 BIPED_WALK_RUN 后再进入上肢控制模式")
        steps = [1002, 1014] if target == 1014 and current == 1005 else [target]
        origin = current
        for step in steps:
            failure = self._issue("set_mode", step)
            if failure:
                return failure
            self._wait_replay_mode(step, origin)
            origin = step
        return {"state": "ready", "accepted": True,
                "mode": MODE_NAMES[target], "mode_value": target,
                "previous_mode": MODE_NAMES.get(current, str(current)),
                "execution_confirmed": True,
                "message": f"已切换至 {MODE_NAMES[target]} 模式并确认就绪"}

    def _wait_replay_mode(self, target, original):
        t = self.transport
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            t.pause(.5)
            info = t.query()
            value = _mode_id(info)
            if value == target and info["status"] == 100 and (info["switch_ready"] or target == 1014):
                return
            if value not in {original, target}:
                raise ValueError("运控进入其他模式，取消后续切换")
        raise TimeoutError("未确认目标模式就绪；不自动重试")

    def _wait_mode(self, target, original):
        t = self.transport
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            t.pause(.5)
            info = t.query()
            if info["value"] == target and info["status"] == 100 and info["switch_ready"]:
                return
            if info["value"] not in {original, target}:
                raise ValueError("运控进入其他模式，取消后续动作")
        raise TimeoutError("未确认目标模式就绪，未发送后续动作；不自动重试")

    @staticmethod
    def _accepted(action, response):
        return {"state": "accepted", "accepted": True, "action": action,
                "task_id": response["task_id"], "response": response,
                "execution_confirmed": False,
                "message": "机器人已接受请求；动作结束以运控状态为准"}



# McPlayerState values on /aima/mc/common/state.
PLAYER_IDLE, PLAYER_PRE_PLAYING, PLAYER_PLAYING, PLAYER_INTERRUPTING, PLAYER_ERROR = range(5)
START_TIMEOUT_S = 5
TRACK_TIMEOUT_S = {"preset": 90, "motion": 240, "posture": 60}
# The whole body: every resource another motion card on this robot could claim.
BODY = ["base", "leg", "waist", "arm_l", "arm_r", "head"]


class MotionTracker:
    """Decide from the controller's own state when an accepted motion has ended.

    `update` is fed every /aima/mc/common/state sample (stamp, fields) and
    returns None while the motion runs, or (ACP status, result) once it ends.
    """

    def __init__(self, action, receipt, original_mode, accepted_at):
        self.action = action
        self.kind = ("posture" if action in BASIC_POSTURES
                     else "preset" if action in PRESETS else "motion")
        self.task_id = receipt.get("task_id")
        self.target = BASIC_POSTURES[action][0] if action in BASIC_POSTURES else None
        self.original = original_mode
        self.accepted_at = accepted_at
        self.started = False
        self.seen_task = False
        self.interrupted = False
        self.last = None

    def _end(self, status, message):
        return status, {"state": {"completed": "finished", "cancelled": "interrupted"}.get(status, "failed"),
                        "action": self.action, "task_id": self.task_id,
                        "execution_confirmed": status == "completed",
                        "observed": self.last, "message": message}

    def update(self, common, now):
        if common is not None and common[0] >= self.accepted_at:
            state = self.last = common[1]
            if self.kind == "posture":
                current = state["action"]
                if (current["value"] == self.target and current["status"] == 100
                        and current["switch_ready"]):
                    return self._end("completed", "运控已切换到目标姿态模式")
                if current["value"] not in (self.original, self.target):
                    return self._end("cancelled" if self.interrupted else "error",
                                     f"运控进入了其他模式（{current['value']}）")
            else:
                if self.task_id and state["task_id"] == self.task_id:
                    self.seen_task = True
                elif self.seen_task and state["task_id"]:
                    return self._end("cancelled", "动作被新的运控请求取代")
                if state["player"] == PLAYER_ERROR:
                    return self._end("error", "运控报告动作播放错误")
                if state["is_fallen"] is True:
                    return self._end("error", "动作过程中运控报告摔倒")
                if state["player"] in (PLAYER_PRE_PLAYING, PLAYER_PLAYING, PLAYER_INTERRUPTING):
                    self.started = True
                elif self.started and state["player"] == PLAYER_IDLE:
                    if self.interrupted:
                        return self._end("cancelled", "动作已被打断")
                    return self._end("completed", "运控报告动作播放结束")
        if self.kind != "posture" and not self.started and now - self.accepted_at > START_TIMEOUT_S:
            return self._end("error", f"受理后 {START_TIMEOUT_S} 秒内未观察到动作开始播放，结果未知")
        if now - self.accepted_at > TRACK_TIMEOUT_S[self.kind]:
            return self._end("error", f"{TRACK_TIMEOUT_S[self.kind]} 秒内未观察到动作结束，结果未知")
        return None


class MotionAction(str):
    """An accepted motion's action_id. The runtime hands it back after the MCP
    reply carrying it is written; only then may its ACP event be sent."""

    __slots__ = ()
    response_mark = "q1_motion_accepted"


class PresetPosturesCard:
    PREFIX = "preset_postures"
    _notify = staticmethod(acp_notify)

    def __init__(self, link):
        self.link = link
        self.link.on_done = self._motion_done
        self._lock = threading.Lock()
        self._enabled = True
        self._last = None
        self._status = None
        self._status_stamp = None
        self._tracking = None            # action_id of the motion still running
        self._outbox = {}                # action_id -> [reply sent?, (status, result) or None]

    def get_tool(self):
        actions = {name: ([], description) for name, description in BASIC_DESCRIPTIONS.items()}
        actions.update({name: ([], f"{label}。确认稳定站立、双脚着地且肢体活动范围内无人和障碍物。")
                        for name, (_, label) in PRESETS.items()})
        actions.update({name: ([], f"全身动作：{label}。确认稳定站立，并留足平坦防滑的动作空间。")
                        for name, (_, label) in MOTIONS.items()})
        movement_actions = list(actions)
        for name in movement_actions:
            params, description = actions[name]
            actions[name] = ([*params, "confirm"], description)
        actions.update(stop_motion=([], "打断正在执行的出厂动作（上肢动画回默认、全身动作退出模仿模式）。"
                                        "不需要 confirm；不是急停，可能被固件拒绝。"),
                       status=([], "刷新运控状态，不运动。"))
        schema = action_schema(actions, {
            "confirm": {"type": "boolean",
                        "description": "每次运动须显式传入 true，确认现场姿态、活动空间及急停准备；不设默认值。"},
        })
        schema["x-is-dangerous"] = True
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": movement_actions}}, "required": ["action"]},
            "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}},
        }]
        schema["x-completion"] = {"actions": movement_actions, "timeout": max(TRACK_TIMEOUT_S.values()) + 10}
        schema["x-resource"] = BODY
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_motion"},
                             "on_interrupt_all": {"action": "stop_motion"}}
        schema["properties"]["action"]["description"] = "；".join(
            f"{name}={label}" for name, (_, label) in {**BASIC_POSTURES, **PRESETS, **MOTIONS}.items()
        ) + "；stop_motion=打断当前动作；status=状态查询"
        definition = tool(self.PREFIX, "actuator",
                          "启元 Q1 出厂动作：躺下、趴下、自主站起、折叠收储、挥手、比心及舞蹈等。"
                          "运动须显式 confirm=true，各动作有独立姿态要求。动作结束（运控报告播放结束或"
                          "到达目标姿态）后才算完成；stop_motion 可随时打断。",
                          schema)
        definition["topic_out"] = []
        return definition

    def start(self):
        with self._lock:
            self._enabled = True
        self.link.start()

    def stop(self):
        with self._lock:
            self._enabled = False
        self.link.cancel()

    def close(self):
        self.stop()
        self.link.close()

    def dispatch(self, action, args):
        if action == "info":
            # Core polls info often; answer from memory, never touch DDS.
            with self._lock:
                age = (time.monotonic() - self._status_stamp
                       if self._status_stamp is not None else None)
                return {"state": "ready" if self._enabled else "idle",
                        "status_snapshot": self._status, "status_age_s": age,
                        "status_fresh": age is not None and age <= 5,
                        "connection_state": self.link.state(),
                        "running_action_id": self._tracking,
                        "last_request": self._last,
                        "message": "选择 status 刷新机身状态；卡片就绪不代表机器人已满足运动条件"}
        if action == "start":
            self.start()
            return {"state": "ready", "message": "等待动作选择；未发送运动指令"}
        if action == "stop":
            self.stop()
            return {"state": "idle", "message": "已停止接收新动作；正在执行的动作请用 stop_motion 打断"}
        if action == "status":
            return self._status_query()
        if action == "stop_motion":
            return self._stop_motion()
        if not isinstance(action, str) or action not in (*PRESETS, *MOTIONS, *BASIC_POSTURES):
            return None
        if not isinstance(args, dict) or args.get("confirm") is not True:
            return {"state": "rejected", "code": "CONFIRM_REQUIRED", "action": action,
                    "accepted": False, "execution_confirmed": False,
                    "mode_request_sent": False, "motion_request_sent": False,
                    "message": "本次运动需要显式传入布尔值 confirm=true；请先确认现场条件，未发送或排队动作"}
        return self._motion(action)

    def _status_query(self):
        result = self.link.request("status", None, STATUS_TIMEOUT_S)
        with self._lock:
            if result.get("state") in {"ready", "not_ready"}:
                self._status = dict(result)
                self._status_stamp = time.monotonic()
            return {**result, "running_action_id": self._tracking, "last_request": self._last}

    def _stop_motion(self):
        with self._lock:
            tracking = self._tracking
        if tracking is None and not self.link.busy():
            # Interrupt hooks fire on every barge-in; with nothing of ours running,
            # sending the robot a reset would be a motion nobody asked for.
            return {"state": "idle", "message": "没有本卡发起的动作在执行，未发送指令"}
        # Abort a request still being prepared (mode switch etc.) before it sends
        # anything more, then ask the controller to end what is playing.
        self.link.cancel()
        result = self.link.request("stop_motion", None, STOP_TIMEOUT_S)
        with self._lock:
            self._last = result
        return result

    def _motion(self, action):
        with self._lock:
            if not self._enabled:
                return {"state": "idle", "message": "卡片已停止，请先启动画布"}
            if self._tracking:
                return {"state": "busy", "running_action_id": self._tracking,
                        "message": "上一个动作还在执行；等它结束或先 stop_motion，本次未发送"}
        action_id = f"q1_motion_{uuid4().hex}"
        result = self.link.request("motion", (action, action_id), REQUEST_TIMEOUT_S)
        with self._lock:
            self._last = result
            if result.get("state") != "accepted" or not result.get("tracking"):
                return result      # rejected, unknown, idle, busy: nothing for Core to wait on
            self._tracking = action_id
            self._outbox[action_id] = [False, None]
        return {**result, "action_id": MotionAction(action_id)}

    def response_sent(self, action_id):
        if isinstance(action_id, MotionAction):
            self._deliver(str(action_id), reply_sent=True)

    def _motion_done(self, action_id, status, result):
        with self._lock:
            if self._tracking == action_id:
                self._tracking = None
            self._last = {**result, "action_id": action_id}
        self._deliver(action_id, outcome=(status, result))

    def _deliver(self, action_id, reply_sent=False, outcome=None):
        with self._lock:
            entry = self._outbox.get(action_id)
            if entry is None:
                return
            if reply_sent:
                entry[0] = True
            if outcome is not None:
                entry[1] = outcome
            if not entry[0] or entry[1] is None:
                return
            del self._outbox[action_id]
        status, result = entry[1]
        threading.Thread(target=self._notify, args=(action_id, status, result, self.PREFIX),
                         kwargs={"retries": 2, "verify_ack": True}, daemon=True).start()
