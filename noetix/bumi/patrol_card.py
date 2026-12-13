"""A local fixed-point inspection workflow with integrated readiness checks."""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import threading
import tempfile
import time
import uuid

from patrol_baseline import PatrolBaselinePlugin, _id, _text


CARD = "patrol"
INSPECTION_TIMEOUT_S = 20
ACP_HANDOFF_S = 0.25


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


class PatrolTelemetry:
    def __init__(self, *, clock=time.monotonic):
        self.clock = clock
        self._lock = threading.Lock()
        self._samples = {}

    def receive(self, channel, value):
        try:
            if isinstance(value, str):
                value = json.loads(value)
            if not isinstance(value, dict):
                raise ValueError("expected telemetry object")
            json.dumps(value, allow_nan=False)
        except (ValueError, TypeError):
            value = None
        with self._lock:
            self._samples[channel] = (self.clock(), deepcopy(value))

    def clear(self):
        with self._lock:
            self._samples.clear()

    def check(self, min_soc, max_age):
        with self._lock:
            samples = deepcopy(self._samples)
        reasons, review, observed = [], [], {}
        for channel in ("battery", "motion"):
            received, sample = samples.get(channel, (None, None))
            age = None if received is None else self.clock() - received
            if sample is None or age is None or not 0 <= age <= max_age:
                review.append(channel + "_missing_invalid_or_stale")
            else:
                observed[channel] = {"age_s": round(age, 3), "sample": sample}
        try:
            if "battery" in observed:
                battery = observed["battery"]["sample"]
                soc = number(battery.get("soc"), "battery.soc")
                alarm = number(battery.get("alarm"), "battery.alarm")
                if not 0 <= soc <= 100 or alarm < 0:
                    raise ValueError("invalid battery fields")
                if soc < min_soc:
                    reasons.append("low_battery")
                if alarm != 0:
                    reasons.append("battery_alarm")
            if "motion" in observed:
                motion = observed["motion"]["sample"]
                if motion.get("fresh") is not True:
                    review.append("motion_source_unhealthy")
                workmode = motion.get("workmode", {}).get("code")
                if type(workmode) is not int:
                    raise ValueError("missing workmode")
                if workmode != 2:
                    reasons.append("workmode_not_walking")
                joints = motion.get("joint_states")
                if not isinstance(joints, list) or len(joints) != 21:
                    raise ValueError("expected 21 joint states")
                ids = [joint.get("motor_id") for joint in joints]
                if any(type(index) is not int for index in ids) or set(ids) != set(range(21)):
                    raise ValueError("invalid joint mapping")
                for joint in joints:
                    error = joint.get("error")
                    if type(error) is not int or error < 0:
                        raise ValueError("missing raw joint error")
                    if error:
                        review.append("joint_raw_error_" + str(joint["motor_id"]) + "_" + str(error))
                    if abs(number(joint.get("velocity"), "joint.velocity")) >= 0.15:
                        reasons.append("robot_is_moving")
        except (ValueError, TypeError, AttributeError):
            review.append("telemetry_fields_invalid")
        return {"state": "blocked" if reasons else "needs_review" if review else "ready",
                "reasons": list(dict.fromkeys(reasons + review)), "observed": observed,
                "freshness_source": "local_ROS_receipt", "hardware_command": False}


class ROSPatrolInputs:
    def __init__(self, namespace, executor, telemetry):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        self.node = Node("bumi_patrol_inputs")
        self.executor = executor
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(String, f"/{namespace}/state/battery",
                                      lambda msg: telemetry.receive("battery", msg.data), qos)
        self.node.create_subscription(String, f"/{namespace}/motion/state",
                                      lambda msg: telemetry.receive("motion", msg.data), qos)
        try:
            executor.add_node(self.node)
        except Exception:
            self.node.destroy_node()
            raise

    def close(self):
        try:
            self.executor.remove_node(self.node)
        finally:
            self.node.destroy_node()


class PatrolPlugin:
    PREFIX = CARD

    def __init__(self, plugin_config, namespace, executor, capture_plugin=None,
                 *, notify_completion, telemetry=None, input_factory=ROSPatrolInputs):
        self._baseline = PatrolBaselinePlugin(plugin_config, namespace, executor)
        self._namespace, self._executor = namespace, executor
        self._capture = capture_plugin
        self._notify_completion = notify_completion
        self.telemetry = telemetry or PatrolTelemetry()
        self._input_factory = input_factory
        self._inputs = None
        self._min_soc = number(plugin_config.get("min_battery_percent", 20), "min_battery_percent")
        self._max_age = number(plugin_config.get("telemetry_max_age_s", 3), "telemetry_max_age_s")
        if not 0 <= self._min_soc <= 100 or not 0 < self._max_age <= 30:
            raise ValueError("invalid patrol readiness thresholds")
        self._report_dir = Path(plugin_config.get("report_dir", "data/patrol"))
        self._lock = threading.RLock()
        self._inspection = None
        self._last_inspection = None
        self._generation = 0
        self._run = None
        self._observations = {}
        self._records = {}
        self._finished = None

    def get_tool(self):
        tool = deepcopy(self._baseline.get_tool())
        tool.update(name=CARD, title="Bumi 固定点巡检", type="actuator",
                    description="Bumi 固定点巡检：操作员先确认位置和视角，Agent 从决策核心的执行器连接调用本卡。"
                                "按 plan/read 读标准、preflight 检查电量/模式/关节/相机、begin 开始，"
                                "inspect 排队拍照并等待同编号 ACP 完成，再 record 填真实图像结论、finish 保存本地报告。"
                                "缺输入或证据不足进入复核；不自动导航，报告 sent=false。默认启用，启动时仅订阅状态。")
        schema = tool["inputSchema"]
        schema["properties"] = {key: value for key, value in schema["properties"].items()
                                if key in ("action", "point_id", "check_id", "run_id", "assessment", "priority")}
        actions = ["info", "start", "stop", "preflight", "begin", "plan", "read", "inspect", "record", "finish"]
        schema["properties"]["action"]["enum"] = actions
        schema["properties"]["action"]["description"] = (
            "调用顺序：start → plan/read → preflight → begin → inspect → 等待 ACP 或查 info → record → finish → stop。"
            "preflight 必须 ready；inspect 的 queued 只表示排队，完成结果才有 inspection_id。")
        schema["properties"]["run_id"]["description"] = "本轮唯一小写编号，最多64字符，使用字母/数字/下划线/连字符；新一轮换新编号。"
        schema["properties"]["point_id"]["description"] = "本轮 plan 返回的点位编号；默认演练点为 fixed-passage，先用 read 确认视角和标准。"
        schema["properties"]["check_id"]["description"] = "该点位 read 返回的 checks[].check_id；默认通道检查为 clear-walkway。"
        schema["properties"]["assessment"]["description"] = "查看本次真实照片后填写的非空单行事实说明，最多480字符；看不清时写明缺证据原因。"
        schema["properties"]["priority"]["description"] = "偏离项的优先级：routine 或 urgent；仅依据实际可核实情况选择。"
        schema["properties"].update({
            "inspection_id": {"type": "string", "description": "本轮 inspect 成功后的 result.inspection_id；从同一 action_id 的 ACP/info 结果取得，不是 action_id。"},
            "decision": {"type": "string", "enum": ["normal", "deviation", "needs_review"],
                         "description": "完整可见且符合标准选 normal；明确偏离选 deviation；无法判断选 needs_review。以工具最终返回的 status 为准。"},
        })
        schema["x-completion"] = {"actions": ["inspect"], "timeout": INSPECTION_TIMEOUT_S}
        schema["x-action-params"] = {
            "start": {"params": [], "description": "建立本卡遥测订阅；返回 ready 仍需另查 preflight。"},
            "stop": {"params": [], "description": "先保存报告再停用；清空当前会话并释放本卡订阅，未完成拍照回报取消。"},
            "info": {"params": [], "description": "查看本轮 run_id、记录及 last_inspection；按本次 action_id 核对拍照状态和结果。"},
            "preflight": {"params": [], "description": "检查电量、模式、关节原始码、遥测和相机；只有 state=ready 才开始，否则返回 reasons。"},
            "begin": {"params": ["run_id"], "required": ["run_id"],
                      "description": "通过预检后创建本轮会话；成功返回 active。每轮使用新的 run_id。"},
            "plan": {"params": [], "description": "读取基线 revision/mode、点位顺序及证据时效；现场确认点位和视角。"},
            "read": {"params": ["point_id"], "required": ["point_id"],
                     "description": "读取点位 view_id、正常标准和 checks；取实际 check_id。"},
            "inspect": {"params": ["point_id"], "required": ["point_id"],
                        "description": "返回 queued/action_id 后等待同编号 ACP；成功结果 awaiting_assessment 提供 inspection_id、capture.file_path 和源帧时间。"},
            "record": {"params": ["inspection_id", "check_id", "decision", "assessment", "priority"],
                       "required": ["inspection_id", "check_id", "decision", "assessment"],
                       "description": "查看本次照片后登记判断；证据绑定本轮采集，过旧/缺时或状态变化可转 needs_review。"},
            "finish": {"params": [], "description": "缺项返回 incomplete/missing_checks；完整时保存 JSON 并返回 completed/report_path。逐项核对 records、all_normal 和 sent=false。"},
        }
        return tool

    def start(self):
        with self._lock:
            if self._inputs is None:
                self._inputs = self._input_factory(self._namespace, self._executor, self.telemetry)
        return {"state": "ready", "hardware_command": False}

    def stop(self, *, wait=True):
        with self._lock:
            self._generation += 1
            # A camera call can outlive this session. Release its slot now,
            # keeping the action ID available to clients polling info.
            inspection, self._inspection = self._inspection, None
            if inspection is not None:
                self._last_inspection = {
                    "action_id": inspection["action_id"], "status": "cancelled",
                    "result": {"state": "cancelled", "hardware_command": False},
                }
            inputs, self._inputs = self._inputs, None
            self._run = None
            self._observations.clear()
            self._records.clear()
            self._finished = None
        if inputs is not None:
            inputs.close()
        self.telemetry.clear()
        if wait and inspection is not None:
            # Give the worker time to send cancellation before bundle shutdown.
            inspection["thread"].join(timeout=6)
        return {"state": "idle", "hardware_command": False}

    def _preflight(self):
        result = self.telemetry.check(self._min_soc, self._max_age)
        try:
            info = self._capture.dispatch("info", {}) if self._capture is not None else {}
            age = info.get("latest_frame_age_s")
            camera_ready = info.get("ok") is True and 0 <= number(age, "camera age") <= 3
        except Exception:
            camera_ready = False
        if not camera_ready:
            result["reasons"].append("camera_unavailable_or_stale")
            if result["state"] == "ready":
                result["state"] = "needs_review"
        return result

    def dispatch(self, action, args):
        if not isinstance(args, dict):
            raise ValueError("patrol arguments must be an object")
        if "baseline_path" in args or "report_dir" in args:
            raise ValueError("paths are operator configuration")
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop(wait=False)
        if action == "preflight":
            return self._preflight()
        if action in ("plan", "read"):
            return self._baseline.dispatch(action, args)
        if action == "info":
            with self._lock:
                return {"state": "active" if self._run else "idle", "run_id": self._run,
                        "records": deepcopy(list(self._records.values())),
                        "active_inspection": self._inspection["action_id"] if self._inspection else None,
                        "last_inspection": deepcopy(self._last_inspection),
                        "preflight": self._preflight(), "hardware_command": False,
                        "topic_in": [], "topic_out": []}
        if action == "begin":
            run_id = _id(args.get("run_id"), "run_id")
            with self._lock:
                check = self._preflight()
                if check["state"] != "ready":
                    return check
                if self._run is not None and not self._finished:
                    return {"state": "active" if self._run == run_id else "busy", "run_id": self._run}
                if self._finished and self._run == run_id:
                    return deepcopy(self._finished)
                self._generation += 1
                self._run, self._finished = run_id, None
                self._records.clear()
                self._observations.clear()
                return {"state": "active", "run_id": run_id, "preflight": check,
                        "plan": self._baseline.dispatch("plan", {}), "hardware_command": False}
        if action == "inspect":
            return self._start_inspection(args)
        if action == "record":
            return self._record(args)
        if action == "finish":
            return self._finish()
        return None

    def _start_inspection(self, args):
        with self._lock:
            if self._inspection is not None:
                return {"state": "busy", "reason": "capture_in_progress", "hardware_command": False}
            if self._run is None or self._finished:
                return {"state": "error", "error": "begin an active patrol first"}
            point = self._baseline.dispatch("read", args)
            check = self._preflight()
            if check["state"] != "ready":
                return check
            action_id = f"{CARD}_inspect_{uuid.uuid4().hex}"
            notify_after = time.monotonic() + ACP_HANDOFF_S
            thread = threading.Thread(target=self._inspect_worker,
                                      args=(action_id, self._generation, point, notify_after),
                                      daemon=True, name="bumi_patrol_inspect")
            self._inspection = {"action_id": action_id, "thread": thread}
            try:
                thread.start()
            except RuntimeError:
                self._inspection = None
                raise
        return {"state": "queued", "action_id": action_id, "hardware_command": False}

    def _owns_inspection(self, action_id, generation):
        # Caller holds _lock. A stopped worker still owes its own ACP completion.
        return (generation == self._generation and self._inspection is not None
                and self._inspection["action_id"] == action_id)

    def _inspect_worker(self, action_id, generation, point, notify_after):
        try:
            with self._lock:
                active = self._owns_inspection(action_id, generation)
            capture = self._capture.dispatch("capture_photo", {}) if active else {}
            if not isinstance(capture, dict):
                raise TypeError("expected a photo capture result")
        except Exception as exc:
            capture = {"ok": False, "error": str(exc)}
        # A cached frame can finish before Core receives the MCP action ID.
        # Allow a short handoff for Core to register that ID before posting.
        remaining = notify_after - time.monotonic()
        if remaining > 0:
            time.sleep(remaining)
        with self._lock:
            owns_slot = self._owns_inspection(action_id, generation)
            if not owns_slot:
                status = "cancelled"
                result = {"state": "cancelled", "hardware_command": False}
            elif capture.get("ok") is not True:
                status = "error"
                result = {"state": "needs_review", "error": "capture_failed",
                          "capture": capture, "hardware_command": False}
            else:
                status = "completed"
                inspection_id = uuid.uuid4().hex
                result = {"state": "awaiting_assessment", "inspection_id": inspection_id,
                          "point": point, "capture": capture, "hardware_command": False}
                self._observations[inspection_id] = deepcopy(result)
            if owns_slot:
                self._last_inspection = {"action_id": action_id, "status": status, "result": deepcopy(result)}
                self._inspection = None
        self._notify_completion(action_id, status, result, CARD)

    def _record(self, args):
        with self._lock:
            if self._run is None or self._finished:
                return {"state": "error", "error": "begin an active patrol first"}
            observation = self._observations.get(args.get("inspection_id"))
            if observation is None:
                raise ValueError("unknown inspection_id for current patrol")
            point, capture = observation["point"], observation["capture"]
            check_id = args.get("check_id")
            checks = {item["check_id"]: item for item in point["checks"]}
            if check_id not in checks:
                raise ValueError("unknown check_id")
            decision = args.get("decision")
            if decision not in ("normal", "deviation", "needs_review"):
                raise ValueError("invalid inspection decision")
            assessment = _text(args.get("assessment"), "assessment", 480)
            evidence = {"point_id": point["point_id"], "view_id": point["view_id"], "kind": "visual",
                        "captured_at": capture.get("frame_captured_at"),
                        "reference": capture.get("file_path"), "observed": assessment}
            request = {"run_id": self._run, "revision": point["revision"],
                       "point_id": point["point_id"], "check_id": check_id,
                       "decision": "deviation" if decision == "normal" else decision,
                       "assessment": assessment, "priority": args.get("priority", "routine"),
                       "evidence": evidence}
            report = self._baseline.dispatch("prepare_report", request)
            readiness = self._preflight()
            if readiness["state"] != "ready":
                report = self._baseline.dispatch("prepare_report", {**request, "decision": "needs_review"})
                report["review_reason"] = "patrol_readiness_changed"
            if decision == "normal" and report["status"] == "deviation_report":
                report.update(status="normal", priority="routine", agent_decision="normal",
                              report_key=report["report_key"].rsplit("/", 1)[0] + "/normal")
            report.update(inspection_id=args["inspection_id"], preflight=readiness, agent_decision=decision,
                          timestamp_source=capture.get("timestamp_source", "unknown"))
            key = (point["point_id"], check_id)
            self._records[key] = report
            return deepcopy(report)

    def _finish(self):
        with self._lock:
            if self._run is None:
                return {"state": "error", "error": "no active patrol"}
            if self._finished is not None:
                return deepcopy(self._finished)
            if self._inspection is not None:
                return {"state": "busy", "reason": "capture_in_progress"}
            plan = self._baseline.dispatch("plan", {})
            expected = []
            for point in plan["points"]:
                detail = self._baseline.dispatch("read", {"point_id": point["point_id"]})
                expected.extend((point["point_id"], check["check_id"]) for check in detail["checks"])
            missing = [list(key) for key in expected if key not in self._records]
            if missing:
                return {"state": "incomplete", "missing_checks": missing, "run_id": self._run}
            result = {"state": "completed", "run_id": self._run,
                      "finished_at": datetime.now(timezone.utc).isoformat(),
                      "records": deepcopy(list(self._records.values())), "sent": False,
                      "all_normal": all(record["status"] == "normal" for record in self._records.values())}
            self._report_dir.mkdir(parents=True, exist_ok=True)
            path = self._report_dir / (self._run + "-" + uuid.uuid4().hex + ".json")
            temporary_path = None
            try:
                with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self._report_dir,
                                                 prefix=".patrol-", suffix=".tmp", delete=False) as output:
                    temporary_path = Path(output.name)
                    json.dump(result, output, ensure_ascii=False, indent=2, allow_nan=False)
                    output.write("\n")
                os.replace(temporary_path, path)
            finally:
                if temporary_path is not None:
                    temporary_path.unlink(missing_ok=True)
            result["report_path"] = str(path)
            self._finished = result
            self._generation += 1
            return deepcopy(result)
