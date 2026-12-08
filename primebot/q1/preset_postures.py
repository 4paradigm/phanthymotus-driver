"""Bumi-style action selector for Q1's documented factory motions.

Hardware RPCs reuse an isolated vendor-DDS process. Starting the
driver/canvas never sends a motion command. A service acknowledgement is not
reported as physical completion.
"""
import json
import multiprocessing
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from preset_acp import post_terminal
from preset_feedback import add_status_panel, status_panel
from preset_pending import PendingMotionStore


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
MODE_NAMES = {1002: "BIPED_WALK_RUN", 1005: "BIPED_WHOLE_BODY_CTRL",
              **{number: name.upper() for name, (number, _) in BASIC_POSTURES.items()}}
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
    def _standing_guard(cls, info, posture, *, require_rpc=True):
        cls._stable(info, require_rpc=require_rpc)
        if info["value"] not in STANDING_MODES:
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
                        "services": self.transport.services(), "message": str(exc), **self.sent}
            return {"state": "unknown" if any(self.sent.values()) else "rejected",
                    "accepted": None if any(self.sent.values()) else False, "execution_confirmed": False,
                    "message": str(exc), **self.sent}

    def _execute(self, action):
        if action not in (*PRESETS, *MOTIONS, *BASIC_POSTURES, "reset", "info"):
            raise ValueError("未知出厂动作")
        t = self.transport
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
        if action == "reset":
            if mode == 1005:
                # DEFAULT_POS only resets the upper-body animation; not an estop.
                failure = self._issue("preset", 0, True)
            elif mode in MIMIC_MODES:
                failure = self._issue("set_mode", 1002)
                if failure is None:
                    self._wait_mode(1002, mode)
            elif mode in {1002, 1012}:
                return {"state": "idle", "message": "当前已是走跑模式，无需复位"}
            else:
                raise ValueError("当前模式不支持动作复位；请使用官方控制方式")
            return failure or self._accepted(action, t.last_response)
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
                "message": "官方运控已接受基础姿态请求；请选择 status 查看当前模式与姿态，并现场确认动作结果。"
                           "请求不会自动重发，也不会自动切换到被动或阻尼模式。"}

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
                "message": "机器人已接受请求；该回执不代表物理动作已完成。复位不是急停。"}


def action_status(result):
    """One row for Core's live JSON table, keyed to the originating SDK request."""
    result = result or {}
    action = result.get("action", "")
    state = result.get("state")
    label = BASIC_POSTURES.get(action) or PRESETS.get(action) or MOTIONS.get(action)
    name = label[1] if label else ("复位" if action == "reset" else action)
    response = result.get("response") or {}
    task_id = result.get("task_id", response.get("task_id"))
    request_state = {
        None: "等待请求", "request_processing": "处理中", "accepted": "已受理",
        "rejected": "已拒绝", "unknown": "结果未知", "cancelled": "已取消",
        "error": "请求出错", "idle": "无需执行",
    }.get(state, "结果未知")
    observed = result.get("observation_source") == "operator"
    if observed and result.get("physical_state") == "completed" and result.get("execution_confirmed") is True:
        progress = "已完成（现场确认）"
    elif observed and result.get("physical_state") == "stopped":
        progress = "已现场确认停止，结果未核实"
    elif result.get("physical_state") == "not_started":
        progress = "未执行"
    elif result.get("physical_state") == "unconfirmed" or state in {"accepted", "unknown"}:
        progress = "待确认"
    else:
        progress = "—"
    return {
        "动作": name, "请求状态": request_state, "动作进度": progress,
        # SDK IDs are uint64; a browser JSON number cannot represent every ID exactly.
        "request_id": result.get("request_id"), "task_id": str(task_id) if task_id is not None else None,
        "SDK返回码": response.get("code"), "SDK状态码": response.get("state"),
        "SDK原因": response.get("reason"), "说明": result.get("message", ""),
    }


class PresetPosturesCard:
    PREFIX = "preset_postures"
    _post_terminal = staticmethod(post_terminal)

    def __init__(self, namespace, ros, robot_domain):
        self.domain = robot_domain
        self.receipt_topic = f"/{namespace}/{self.PREFIX}/request_result"
        self.output = [{"topic": self.receipt_topic, "format": "data/json"}]
        self._panel_lock = threading.Lock()
        self._panel_row = action_status(None)
        self._receipt_subscribers = 0
        self._receipt_node = None
        self._receipt_publisher = None
        if ros is not None:
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from std_msgs.msg import String

            self._receipt_node = Node("primebot_q1_preset_receipts", context=ros.ctx_core)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._receipt_publisher = self._receipt_node.create_publisher(String, self.receipt_topic, qos)
            self._receipt_node.create_timer(1.0, self._replay_on_connect)
            ros.executor_core.add_node(self._receipt_node)
        self._state_lock = threading.Lock()
        self._call_lock = threading.Lock()
        self._enabled = True
        self._active = None
        self._active_request_id = None
        self._request_thread = None
        self._store = PendingMotionStore("/var/lib/primebot-q1") if ros is not None else None
        self._storage_error = None
        try:
            self._last = self._store.load() if self._store else None
        except (OSError, ValueError) as exc:
            # An unreadable pending request must not take down the battery card
            # or permit another movement. Keep status available for diagnosis.
            self._last = None
            self._storage_error = f"无法读取上次动作记录，本卡已暂停运动：{exc}"
            self._publish_receipt({"state": "error", "message": self._storage_error})
        self._pending_physical_id = self._last["request_id"] if self._last else None
        if self._last:
            self._publish_receipt(self._last)
        self._status = None
        self._status_stamp = None
        self._worker = None
        self._worker_ready = False
        self._worker_started = None

    def get_tool(self):
        actions = {name: ([], description) for name, description in BASIC_DESCRIPTIONS.items()}
        actions.update({name: ([], f"{label}。确认稳定站立、双脚着地且肢体活动范围内无人和障碍物。")
                        for name, (_, label) in PRESETS.items()})
        actions.update({name: ([], f"全身动作：{label}。确认稳定站立，并留足平坦防滑的动作空间。")
                        for name, (_, label) in MOTIONS.items()})
        actions.update(reset=([], "复位上肢动画，或请求结束全身动作返回走跑模式；不是急停，可能被固件拒绝。"),
                       status=([], "刷新运控状态和上次请求，不运动。"))
        movement_actions = [name for name in actions if name != "status"]
        for name in movement_actions:
            params, description = actions[name]
            actions[name] = ([*params, "confirm"], description)
        schema = action_schema(actions, {
            "confirm": {"type": "boolean",
                        "description": "每次运动须显式传入 true，确认现场姿态、活动空间及急停准备；不设默认值。"},
        })
        schema["x-is-dangerous"] = True
        schema["allOf"] = [{
            "if": {"properties": {"action": {"enum": movement_actions}}, "required": ["action"]},
            "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}},
        }]
        schema["x-completion"] = {"actions": movement_actions}
        schema["properties"]["action"]["description"] = "；".join(
            f"{name}={label}" for name, (_, label) in {**BASIC_POSTURES, **PRESETS, **MOTIONS}.items()
        ) + "；reset=动作复位；status=状态查询"
        add_status_panel(schema)
        return tool(
            self.PREFIX, "actuator",
            "启元 Q1 出厂动作：躺下、趴下、自主站起、折叠收储、挥手、比心及舞蹈等。"
            "运动须显式 confirm=true，各动作有独立姿态要求，开启画布不会运动。请求立即返回 request_id，"
            "请求处理结果发布到卡片输出话题，也可在 info/status 的 last_request 中查询。"
            "厂家受理回执不代表动作完成。",
            schema, topic_out=self.output,
        )

    def start(self):
        with self._state_lock:
            self._enabled = True

    def stop(self):
        with self._state_lock:
            self._enabled = False
            if self._active:
                self._active[0].set()

    def close(self):
        """Release the read-only idle worker on driver/test shutdown."""
        self.stop()
        with self._call_lock:
            self._dispose_worker()
            if self._receipt_node is not None:
                with self._panel_lock:
                    self._receipt_publisher = None
                self._receipt_node.destroy_node()
                self._receipt_node = None

    def _dispose_worker(self):
        if self._worker is None:
            return
        process, channel, cancelled = self._worker
        self._worker = None
        self._worker_ready = False
        cancelled.set()
        try:
            channel.send(None)
        except (BrokenPipeError, OSError):
            pass
        process.join(timeout=1)
        if process.is_alive():
            process.terminate()
            process.join(timeout=2)
        channel.close()

    def _connection(self):
        if self._worker is not None and not self._worker[0].is_alive():
            self._dispose_worker()
        if self._worker is None:
            from preset_robot import run_worker
            ctx = multiprocessing.get_context("spawn")
            channel, peer = ctx.Pipe()
            cancelled = ctx.Event()
            process = ctx.Process(target=run_worker, args=(self.domain, peer, cancelled), daemon=True)
            try:
                process.start()
            except Exception:
                channel.close()
                peer.close()
                raise
            peer.close()
            self._worker = (process, channel, cancelled)
            self._worker_started = time.monotonic()
        return self._worker

    def _initialization_ready(self, receiver):
        if self._worker_ready:
            return True
        if receiver.poll():
            packet = receiver.recv()
            if packet["event"] != "initialized":
                raise RuntimeError(packet.get("data", {}).get("message", "DDS 初始化失败"))
            self._worker_ready = True
        elif time.monotonic() - self._worker_started > 60:
            raise TimeoutError("DDS 初始化超时；本次未发送或排队任何动作")
        return self._worker_ready

    def dispatch(self, action, args):
        # Core polls info frequently with a short timeout. It must never wait
        # for DDS discovery or spawn a process; status is an explicit query.
        if action == "action_status":
            return status_panel()
        if action == "report_observation":
            return self._report_observation(args)
        if action == "info":
            with self._state_lock:
                age = (time.monotonic() - self._status_stamp
                       if self._status_stamp is not None else None)
                with self._panel_lock:
                    row = dict(self._panel_row)
                return {"state": "ready" if self._enabled else "idle",
                        "topic_out": self.output, "action_status": row,
                        "status_snapshot": self._status, "status_age_s": age,
                        "status_fresh": age is not None and age <= 5,
                        "connection_state": ("ready" if self._worker_ready else
                                             "initializing" if self._worker else "idle"),
                        "last_request": self._last,
                        "active_request_id": self._active_request_id,
                        "pending_physical_id": self._pending_physical_id,
                        "message": "选择 status 刷新机身状态；卡片就绪不代表机器人已满足运动条件"}
        if action == "start":
            self.start()
            return {"state": "ready", "message": "等待动作选择；未发送运动指令"}
        if action == "stop":
            self.stop()
            return {"state": "idle", "message": "已取消后续调度；已送达机器人的动作不保证停止，请使用官方急停"}
        if not isinstance(action, str) or action not in (*PRESETS, *MOTIONS, *BASIC_POSTURES, "reset", "status"):
            return None
        if action != "status" and (not isinstance(args, dict) or args.get("confirm") is not True):
            return {"state": "rejected", "code": "CONFIRM_REQUIRED", "action": action,
                    "accepted": False, "execution_confirmed": False,
                    "mode_request_sent": False, "motion_request_sent": False,
                    "message": "本次运动需要显式传入布尔值 confirm=true；请先确认现场条件，未发送或排队动作"}
        action = "info" if action == "status" else action
        if not self._call_lock.acquire(blocking=False):
            return {"state": "busy", "message": "已有请求处理中；本次请求未排队"}
        progress = {"mode_request_sent": False, "motion_request_sent": False}
        handed_off = False
        try:
            with self._state_lock:
                if not self._enabled and action != "info":
                    return {"state": "idle", "message": "卡片已停止，请先启动画布"}
                if action != "info" and self._storage_error:
                    return {"state": "error", "message": self._storage_error, **progress}
                if action != "info" and self._pending_physical_id:
                    return {"state": "busy", "pending_physical_id": self._pending_physical_id,
                            "message": "上一动作的物理结果待确认；请在动作状态栏查看。本次未发送或排队。"}
                process, receiver, cancelled = self._connection()
                if not self._initialization_ready(receiver):
                    # Initialization never queues a motion for later replay.
                    return {"state": "initializing", **progress,
                            "execution_confirmed": False,
                            "message": "正在建立机身连接；本次未发送或排队动作，请稍后重新执行"}
                cancelled.clear()
                self._active = (cancelled, process)
                if action != "info":
                    request_id = f"q1_request_{uuid4().hex}"
                    pending = {"state": "request_processing", "request_id": request_id,
                               "action_id": request_id, "action": action,
                               "request_finished": False, "execution_confirmed": False,
                               "message": "正在处理请求，等待 SDK 回执"}
                    # Reserve the physical action before the worker can send a command.
                    if self._store:
                        self._store.save(pending)
                    self._pending_physical_id = request_id
                    self._active_request_id = request_id
                    self._request_thread = threading.Thread(
                        target=self._run_async, args=(action, request_id, process, receiver, cancelled),
                        name="q1_preset_request", daemon=True)
                    # Reserve the call lock before returning. The worker owns
                    # it through result storage; concurrent requests never queue.
                    self._request_thread.start()
                    handed_off = True
                    # The worker first acquires state_lock, so it cannot publish its
                    # final receipt before this initial status has been displayed.
                    self._publish_receipt(pending)
                    return pending
            return self._perform_request(action, process, receiver, cancelled)
        except Exception as exc:
            with self._state_lock:
                self._dispose_worker()
                if not handed_off and self._active_request_id is not None:
                    # Thread creation/start failed before the IPC hand-off.
                    self._clear_physical()
            return {"state": "error", "execution_confirmed": False,
                    "message": str(exc), **progress}
        finally:
            if not handed_off:
                self._finish_request()

    def _perform_request(self, action, process, receiver, cancelled):
        progress = {"mode_request_sent": False, "motion_request_sent": False}
        try:
            with self._state_lock:
                # stop() may win after dispatch but before the async worker runs.
                # Do not clear cancellation here or replay that stopped request.
                if cancelled.is_set():
                    return {"state": "cancelled", "accepted": False,
                            "execution_confirmed": False, **progress,
                            "message": "请求在发送前已取消"}
                receiver.send((action, time.monotonic() + 22))
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                if receiver.poll(.1):
                    packet = receiver.recv()
                    if packet["event"] == "progress":
                        progress.update(packet["data"])
                    else:
                        result = packet["data"]
                        with self._state_lock:
                            if action == "info":
                                self._status = dict(result)
                                self._status_stamp = time.monotonic()
                                result["last_request"] = self._last
                        return result
                if not process.is_alive():
                    raise RuntimeError("动作请求进程退出，结果未确认")
            raise TimeoutError("动作请求超时；不自动重试")
        except Exception as exc:
            with self._state_lock:
                self._dispose_worker()
            result = {"state": "unknown", "execution_confirmed": False,
                      "message": str(exc), **progress}
            return result

    @staticmethod
    def _no_motion(result):
        """Only close ACP when the outcome excludes motion from every SDK call."""
        if result["state"] not in {"rejected", "cancelled", "idle"}:
            return False
        if result.get("mode_request_sent") is False and result.get("motion_request_sent") is False:
            return True
        # Documented SetMcPresetMotion non-interruptible rejection. A preceding
        # accepted mode change must still be accounted for independently.
        response = result.get("response") or {}
        return (result["state"] == "rejected" and result.get("mode_request_sent") is False
                and result.get("motion_request_sent") is True and result["action"] in PRESETS
                and response.get("code") == 1 and response.get("state") == 400)

    def _clear_physical(self):
        if self._store:
            self._store.clear()
        self._pending_physical_id = None

    def _report_observation(self, args):
        args = args if isinstance(args, dict) else {}
        request_id, observed = args.get("request_id"), args.get("observed")
        with self._state_lock:
            if (not request_id or request_id != self._pending_physical_id
                    or not self._last or self._last["request_id"] != request_id
                    or not self._last["request_finished"] or self._active_request_id):
                return {"state": "rejected", "message": "待确认的请求已变化或仍在处理，请刷新状态栏。"}
            if args.get("confirm") is not True or observed not in ("completed", "stopped"):
                return {"state": "rejected", "message": "需要明确选择并确认本次动作的现场结果。"}
            completed = observed == "completed"
            if completed and self._last["state"] != "accepted":
                return {"state": "rejected", "message": "该请求未确认受理，只能记录已停止、结果未核实。"}
            result = {**self._last, "physical_state": observed, "execution_confirmed": completed,
                      "observation_source": "operator",
                      "message": "现场已确认该动作执行完成。" if completed else "现场已确认停止，动作结果未核实。"}
            try:
                self._clear_physical()
            except OSError as exc:
                return {"state": "error", "message": f"无法保存本次现场确认，仍保留动作等待：{exc}"}
            self._last = result
            self._publish_receipt(result)
        self._notify_terminal(request_id, "completed" if completed else "error", result)
        return result

    def _notify_terminal(self, request_id, status, result):
        if self._post_terminal(request_id, status, result):
            return
        with self._state_lock:
            if self._last is result:
                self._last = {**result, "acp_delivery": "unconfirmed",
                              "message": result.get("message", "") + " Core 终态通知未确认送达。"}
                self._publish_receipt(self._last)

    def _run_async(self, action, request_id, process, receiver, cancelled):
        try:
            try:
                result = self._perform_request(action, process, receiver, cancelled)
            except Exception as exc:
                result = {"state": "unknown", "message": str(exc)}
            result = {**result, "action": action, "request_id": request_id, "action_id": request_id,
                      "request_finished": True, "execution_confirmed": False}
            no_motion = self._no_motion(result)
            result["physical_state"] = "not_started" if no_motion else "unconfirmed"
            with self._state_lock:
                try:
                    if no_motion:
                        self._clear_physical()
                    elif self._store:
                        self._store.save(result)
                except (OSError, ValueError) as exc:
                    # Keep the earlier write-ahead record and the in-memory gate.
                    result["message"] = result.get("message", "") + f" 待确认记录写入失败：{exc}"
                self._last = result
                self._publish_receipt(result)
            if no_motion:
                terminal = "error" if result["state"] == "rejected" else "cancelled"
                self._notify_terminal(request_id, terminal, result)
        finally:
            self._finish_request()

    def _publish_receipt(self, result):
        with self._panel_lock:
            self._panel_row = action_status(result)
            self._send_panel_locked()

    def _replay_on_connect(self):
        # Core's inspection subscription is volatile. A late subscriber needs
        # the current row even if the last transition preceded DDS discovery.
        with self._panel_lock:
            if self._receipt_publisher is None:
                return
            try:
                count = self._receipt_publisher.get_subscription_count()
            except Exception as exc:
                print(f"[q1] status subscriber count unavailable ({type(exc).__name__})", flush=True)
                return
            if count > self._receipt_subscribers:
                self._send_panel_locked()
            self._receipt_subscribers = count

    def _send_panel_locked(self):
        if self._receipt_publisher is None:
            return
        try:
            from std_msgs.msg import String
            # Core updates this single table row in place across all request states.
            data = json.dumps({"动作状态": [self._panel_row]}, ensure_ascii=False)
            self._receipt_publisher.publish(String(data=data))
        except Exception as exc:
            print(f"[q1] status panel publish failed ({type(exc).__name__}); cached in info", flush=True)

    def _finish_request(self):
        with self._state_lock:
            if self._active:
                self._active[0].set()
            self._active = None
            self._active_request_id = None
        self._call_lock.release()
