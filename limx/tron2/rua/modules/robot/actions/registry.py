"""Tool registry, schema validation, switches, MCP exports, head calibration, and execution service."""

from __future__ import annotations

import asyncio
import base64
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import time
from typing import Any, Deque, Dict, Iterable, List, Optional
import uuid

from ....core import atomic_write_json
from ..transport import RobotControlError
from .algorithms.camera_geometry import HeadCalibrationStore, solve_head_calibration
from .base import TOOL_KIND_LABELS, RecorderHook, ToolContext, ToolError, ToolModule


def _validate_against_schema(schema: Dict[str, Any], arguments: Any) -> Dict[str, Any]:
    """Validate tool call arguments strictly against an object JSON Schema."""
    if arguments is None:
        arguments = {}
    if not isinstance(arguments, dict):
        raise ToolError("Tool 参数必须是 JSON 对象", code="invalid_arguments", http_status=400)

    props: Dict[str, Dict[str, Any]] = schema.get("properties") or {}
    required: List[str] = list(schema.get("required") or [])
    allow_additional = schema.get("additionalProperties", True)

    if allow_additional is False:
        extra = sorted(set(arguments.keys()) - set(props.keys()))
        if extra:
            raise ToolError(
                f"包含未定义的参数: {', '.join(extra)}",
                code="invalid_arguments",
                http_status=400,
            )

    missing = [key for key in required if key not in arguments or arguments[key] is None]
    if missing:
        raise ToolError(
            f"缺少必填参数: {', '.join(missing)}",
            code="invalid_arguments",
            http_status=400,
        )

    cleaned: Dict[str, Any] = {}
    for key, val in arguments.items():
        if val is None and key not in required:
            continue
        spec = props.get(key)
        if spec is None:
            cleaned[key] = val
            continue
        expected_type = spec.get("type")
        if expected_type == "number":
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ToolError(f"参数 {key} 必须是有限数字", code="invalid_arguments", http_status=400)
            fval = float(val)
            if "minimum" in spec and fval < float(spec["minimum"]):
                raise ToolError(
                    f"参数 {key}={fval} 小于下限 {spec['minimum']}",
                    code="invalid_arguments",
                    http_status=400,
                )
            if "maximum" in spec and fval > float(spec["maximum"]):
                raise ToolError(
                    f"参数 {key}={fval} 超过上限 {spec['maximum']}",
                    code="invalid_arguments",
                    http_status=400,
                )
            cleaned[key] = fval
        elif expected_type == "integer":
            if isinstance(val, bool) or not isinstance(val, int):
                raise ToolError(f"参数 {key} 必须是整数", code="invalid_arguments", http_status=400)
            if "minimum" in spec and val < int(spec["minimum"]):
                raise ToolError(
                    f"参数 {key}={val} 小于下限 {spec['minimum']}",
                    code="invalid_arguments",
                    http_status=400,
                )
            if "maximum" in spec and val > int(spec["maximum"]):
                raise ToolError(
                    f"参数 {key}={val} 超过上限 {spec['maximum']}",
                    code="invalid_arguments",
                    http_status=400,
                )
            cleaned[key] = val
        elif expected_type == "string":
            if not isinstance(val, str):
                raise ToolError(f"参数 {key} 必须是字符串", code="invalid_arguments", http_status=400)
            enum_vals = spec.get("enum")
            if enum_vals is not None and val not in enum_vals:
                raise ToolError(
                    f"参数 {key}={val!r} 无效，可选值: {', '.join(map(str, enum_vals))}",
                    code="invalid_arguments",
                    http_status=400,
                )
            cleaned[key] = val
        elif expected_type == "boolean":
            if not isinstance(val, bool):
                raise ToolError(f"参数 {key} 必须是布尔值", code="invalid_arguments", http_status=400)
            cleaned[key] = val
        else:
            cleaned[key] = val

    return cleaned


def matches_pose(state: Dict[str, Any], pose: Dict[str, Any]) -> bool:
    head = state.get("head") or {}
    return bool(
        state.get("connected")
        and pose.get("serial")
        and state.get("serial") == pose["serial"]
        and not (state.get("motion") or {}).get("busy")
        and all(
            head.get(k) is not None
            and not isinstance(head.get(k), bool)
            and abs(float(head[k]) - float(pose[k])) <= 0.5
            for k in ("pitch_deg", "yaw_deg")
        )
    )


class ToolService:
    """Hosts ToolModule plugins, switches, MCP exports, head calibration, and execution routing."""

    def __init__(self, registry: Any, *, data_dir: str | Path = ".") -> None:
        self.data_dir = Path(data_dir)
        self.switches = self.data_dir / "tool_switches.json"
        self.disabled: set[str] = (
            set(json.loads(self.switches.read_text(encoding="utf-8")))
            if self.switches.exists()
            else set()
        )
        self.registry = registry
        self.calibration = HeadCalibrationStore(self.data_dir)
        self.context = ToolContext(registry, calibration=self.calibration, data_dir=self.data_dir)
        self._tools: Dict[str, ToolModule] = {}
        self._history: Deque[Dict[str, Any]] = deque(maxlen=100)

    def register_tool(self, tool: ToolModule) -> None:
        if not tool.name:
            raise ValueError("ToolModule must define a non-empty `name`")
        if tool.name in self._tools:
            raise ValueError(f"Duplicate tool name: {tool.name}")
        if tool.name in self.disabled or (tool.requires_calibration and not self.calibration.is_calibrated()):
            tool.enabled = False
        self._tools[tool.name] = tool

    def sync_calibration_tools(self, *, enable_if_calibrated: bool = True) -> List[str]:
        ready = self.calibration.is_calibrated()
        names = {t.name for t in self._tools.values() if t.requires_calibration}
        if ready and not enable_if_calibrated:
            self._save_disabled(self.disabled | names)
        for name in names:
            self._tools[name].enabled = ready and name not in self.disabled
        return sorted(names)

    def _save_disabled(self, names: set[str]) -> None:
        atomic_write_json(self.switches, sorted(names))
        self.disabled = set(names)

    def register_many(self, tools: Iterable[ToolModule]) -> None:
        for tool in tools:
            self.register_tool(tool)

    def get_tool(self, name: str) -> ToolModule:
        try:
            return self._tools[name]
        except KeyError as exc:
            raise ToolError(f"未找到 Tool: {name}", code="tool_not_found", http_status=404) from exc

    def list_tools(self, *, include_disabled: bool = False) -> List[ToolModule]:
        tools = sorted(self._tools.values(), key=lambda t: (t.order, t.name))
        if include_disabled:
            return tools
        return [t for t in tools if t.enabled]

    def list_admin_tools(self) -> List[Dict[str, Any]]:
        return [t.to_admin_dict() for t in self.list_tools(include_disabled=True)]

    def export_tools(self, fmt: str = "mcp") -> List[Dict[str, Any]]:
        """Export ONLY enabled tools in mcp / anthropic / openai format for LLM agents."""
        enabled_tools = self.list_tools(include_disabled=False)
        if fmt == "mcp":
            return [t.to_mcp_definition() for t in enabled_tools]
        if fmt == "anthropic":
            return [t.to_anthropic_definition() for t in enabled_tools]
        if fmt == "openai":
            return [t.to_openai_definition() for t in enabled_tools]
        raise ToolError(f"不支持的导出格式: {fmt}（可选 mcp / anthropic / openai）", code="invalid_format")

    def export_mcp_tools(self) -> List[Dict[str, Any]]:
        return self.export_tools("mcp")

    def export_anthropic_tools(self) -> List[Dict[str, Any]]:
        return self.export_tools("anthropic")

    def export_openai_tools(self) -> List[Dict[str, Any]]:
        return self.export_tools("openai")

    def set_tool_enabled(self, name: str, enabled: bool) -> Dict[str, Any]:
        tool = self.get_tool(name)
        if enabled and tool.requires_calibration and not self.calibration.is_calibrated():
            raise ToolError("请先完成头部标定", code="calibration_required", http_status=409)
        self._save_disabled(self.disabled - {name} if enabled else self.disabled | {name})
        tool.enabled = enabled
        return tool.to_admin_dict()

    def set_all_enabled(self, enabled: bool) -> List[Dict[str, Any]]:
        self._save_disabled(set() if enabled else set(self._tools))
        for t in self._tools.values():
            t.enabled = enabled
        self.sync_calibration_tools()
        return self.list_admin_tools()

    def get_history(self, limit: int = 50) -> List[Dict[str, Any]]:
        items = list(self._history)
        return items[-max(1, min(limit, 100)) :][::-1]

    def summary(self) -> Dict[str, Any]:
        ordered = self.list_tools(include_disabled=True)
        total = len(ordered)
        enabled = sum(1 for t in ordered if t.enabled)
        by_kind: Dict[str, Dict[str, Any]] = {}
        for kind_key, label in TOOL_KIND_LABELS.items():
            matched = [t for t in ordered if t.kind == kind_key]
            by_kind[kind_key] = {
                "label": label,
                "total": len(matched),
                "enabled": sum(1 for t in matched if t.enabled),
            }
        return {
            "total_tools": total,
            "enabled_tools": enabled,
            "disabled_tools": total - enabled,
            "enabled_names": [t.name for t in ordered if t.enabled],
            "by_kind": by_kind,
        }

    # ── ToolRegistryPort extensions (decouples tools/recorder from robot internals) ──

    def set_transfer_recorder(self, hook: Optional[RecorderHook]) -> None:
        self.context.record_upper = hook

    def get_head_calibration(self) -> Dict[str, Any]:
        return self.calibration.load() or {"calibrated": False, "points": []}

    async def _require_settled(self) -> Dict[str, Any]:
        try:
            state = await self.context.robot.get_state(fresh=True)
        except (ValueError, RobotControlError) as exc:
            raise ToolError(str(exc), code="robot_not_settled", http_status=409) from exc
        if not state.get("connected") or not state.get("head") or (state.get("motion") or {}).get("busy"):
            raise ToolError("请确认设备在线且已停稳", code="robot_not_settled", http_status=409)
        return state

    async def sample_head_calibration(self) -> Dict[str, Any]:
        state = await self._require_settled()
        serial = state.get("serial")
        head = state.get("head") or {}
        if not isinstance(serial, str) or not serial:
            raise ToolError("请确认设备在线且已停稳", code="robot_not_settled", http_status=409)
        pitch = head.get("pitch_deg")
        yaw = head.get("yaw_deg")
        if (
            isinstance(pitch, bool)
            or not isinstance(pitch, (int, float))
            or not math.isfinite(pitch)
            or isinstance(yaw, bool)
            or not isinstance(yaw, (int, float))
            or not math.isfinite(yaw)
        ):
            raise ToolError("头部姿态数据无效", code="invalid_pose", http_status=409)
        pose = {"serial": serial, "pitch_deg": float(pitch), "yaw_deg": float(yaw)}
        try:
            frame = await self.context.robot.capture_cameras(["head"], as_base64=True)
        except (ValueError, TimeoutError, asyncio.TimeoutError) as exc:
            raise ToolError("无法获取头图", code="camera_unavailable", http_status=503) from exc
        after = await self._require_settled()
        if not matches_pose(after, pose):
            raise ToolError("云台姿态变化，请重新采样", code="pose_changed", http_status=409)
        eef = state.get("eef") or {}
        after_eef = after.get("eef") or {}
        tcp = {k: v["position_mm"] for k, v in eef.items() if v}
        if (
            not tcp
            or any(not after_eef.get(k) for k in tcp)
            or any(
                abs(x - y) > 2.0
                for k, p in tcp.items()
                for x, y in zip(p, after_eef[k]["position_mm"])
            )
        ):
            raise ToolError("末端状态变化，请重新采样", code="tcp_changed", http_status=409)
        return {"pose": pose, "tcp": tcp, "image": frame["images"][0]}

    async def solve_head_calibration(
        self,
        *,
        points: List[Dict[str, Any]],
        pose: Dict[str, Any],
        image_width: int = 640,
        image_height: int = 480,
        default_table_z_mm: float = -393.0,
        auto_enable_tools: bool = True,
    ) -> Dict[str, Any]:
        raw_pose = pose.model_dump() if hasattr(pose, "model_dump") else pose
        try:
            if not isinstance(raw_pose, dict):
                raise TypeError("pose must be a dict")
            serial = raw_pose["serial"]
            pitch = raw_pose["pitch_deg"]
            yaw = raw_pose["yaw_deg"]
            if (
                not isinstance(serial, str)
                or not serial.strip()
                or isinstance(pitch, bool)
                or not isinstance(pitch, (int, float))
                or not math.isfinite(pitch)
                or isinstance(yaw, bool)
                or not isinstance(yaw, (int, float))
                or not math.isfinite(yaw)
            ):
                raise ValueError("invalid pose fields")
            pose_dict = {"serial": serial, "pitch_deg": float(pitch), "yaw_deg": float(yaw)}
        except (KeyError, TypeError, ValueError) as exc:
            raise ToolError("设备或云台姿态无效", code="invalid_pose", http_status=422) from exc

        if not matches_pose(await self._require_settled(), pose_dict):
            raise ToolError("设备或云台姿态与样本不一致", code="pose_mismatch", http_status=409)
        if self.context.robot.operator_task:
            raise ToolError("当前控制任务尚未结束", code="motion_busy", http_status=409)
        try:
            cal = solve_head_calibration(
                points,
                image_width=image_width,
                image_height=image_height,
                default_table_z_mm=default_table_z_mm,
            )
            cal["pose"] = pose_dict
            self.calibration.save(cal)
        except (ValueError, ArithmeticError, TypeError, IndexError) as exc:
            raise ToolError("无法求解，请检查标定点分布和数值", code="calibration_failed", http_status=422) from exc
        self.sync_calibration_tools(enable_if_calibrated=auto_enable_tools)
        return {"calibration": cal, "summary": self.summary()}

    def clear_head_calibration(self) -> Dict[str, Any]:
        if self.context.robot.operator_task:
            raise ToolError("当前控制任务尚未结束", code="motion_busy", http_status=409)
        cleared = self.calibration.clear()
        self.sync_calibration_tools()
        return {"cleared": cleared, "summary": self.summary()}

    # ── Execution ──────────────────────────────────────────────────────────────

    async def call_tool(
        self,
        name: str,
        args: Optional[Dict[str, Any]] = None,
        *,
        caller: str = "web",
    ) -> Dict[str, Any]:
        tool = self.get_tool(name)
        if not tool.enabled:
            raise ToolError(
                f"Tool '{name}' 当前已关闭，不对外提供调用",
                code="tool_disabled",
                http_status=403,
            )

        cleaned_args = _validate_against_schema(tool.input_schema, args)
        call_id = f"tool_{uuid.uuid4().hex[:10]}"
        started = time.monotonic()
        ts = datetime.now().astimezone().isoformat(timespec="seconds")

        try:
            if tool.requires_calibration:
                cal = self.calibration.load() or {}
                pose = cal.get("pose")
                state = await self.context.robot.get_state(fresh=True)
                if not pose or not matches_pose(state, pose) or not tool.enabled:
                    raise ToolError("头部姿态或设备与标定不匹配，请重新核对", code="pose_mismatch", http_status=409)
            raw_result = await tool.execute(cleaned_args, self.context)
            tool_images: List[Dict[str, Any]] = []
            if isinstance(raw_result, dict) and "_tool_images" in raw_result:
                raw_result = dict(raw_result)
                raw_imgs = raw_result.pop("_tool_images") or []
                for item in raw_imgs:
                    if isinstance(item, dict) and isinstance(item.get("jpeg_bytes"), (bytes, bytearray)):
                        tool_images.append(
                            {
                                "key": str(item.get("key") or "tool_img"),
                                "label": str(item.get("label") or item.get("key") or "工具图像"),
                                "jpeg_bytes": bytes(item["jpeg_bytes"]),
                                "width": item.get("width"),
                                "height": item.get("height"),
                            }
                        )

            elapsed_s = round(time.monotonic() - started, 3)
            status = str(raw_result.get("status", "completed")) if isinstance(raw_result, dict) else "completed"
            tool.call_count += 1
            tool.last_status = status
            tool.last_called_at = ts
            tool.last_elapsed_s = elapsed_s

            record = {
                "call_id": call_id,
                "timestamp": ts,
                "caller": caller,
                "tool": tool.name,
                "title": tool.title,
                "kind": tool.kind,
                "kind_label": TOOL_KIND_LABELS.get(tool.kind, tool.kind),
                "source_module": tool.source_module,
                "target_subsystem": tool.target_subsystem,
                "arguments": cleaned_args,
                "status": status,
                "elapsed_s": elapsed_s,
                "images_count": len(tool_images),
                "summary": raw_result.get("message", "") if isinstance(raw_result, dict) else "",
                "result": raw_result,
            }
            self._history.append(record)
            response: Dict[str, Any] = {
                "call_id": call_id,
                "tool": tool.name,
                "kind": tool.kind,
                "modifies_robot_state": tool.modifies_robot_state,
                "status": status,
                "elapsed_s": elapsed_s,
                "result": raw_result,
            }
            if tool_images:
                if caller == "agent":
                    response["tool_images"] = tool_images
                else:
                    response["images_preview"] = [
                        {
                            "key": img["key"],
                            "label": img["label"],
                            "width": img["width"],
                            "height": img["height"],
                            "mime_type": "image/jpeg",
                            "data_b64": base64.b64encode(img["jpeg_bytes"]).decode("ascii"),
                            "data_url": "data:image/jpeg;base64,"
                            + base64.b64encode(img["jpeg_bytes"]).decode("ascii"),
                        }
                        for img in tool_images
                    ]
            return response
        except ToolError as exc:
            elapsed_s = round(time.monotonic() - started, 3)
            tool.call_count += 1
            tool.last_status = "error"
            tool.last_called_at = ts
            tool.last_elapsed_s = elapsed_s
            self._history.append(
                {
                    "call_id": call_id,
                    "timestamp": ts,
                    "caller": caller,
                    "tool": tool.name,
                    "title": tool.title,
                    "kind": tool.kind,
                    "kind_label": TOOL_KIND_LABELS.get(tool.kind, tool.kind),
                    "source_module": tool.source_module,
                    "target_subsystem": tool.target_subsystem,
                    "arguments": cleaned_args,
                    "status": "error",
                    "elapsed_s": elapsed_s,
                    "summary": str(exc),
                    "error": {"code": exc.code, "message": str(exc)},
                }
            )
            raise
        except RobotControlError as exc:
            elapsed_s = round(time.monotonic() - started, 3)
            tool.call_count += 1
            tool.last_status = "error"
            tool.last_called_at = ts
            tool.last_elapsed_s = elapsed_s
            self._history.append(
                {
                    "call_id": call_id,
                    "timestamp": ts,
                    "caller": caller,
                    "tool": tool.name,
                    "title": tool.title,
                    "kind": tool.kind,
                    "kind_label": TOOL_KIND_LABELS.get(tool.kind, tool.kind),
                    "source_module": tool.source_module,
                    "target_subsystem": tool.target_subsystem,
                    "arguments": cleaned_args,
                    "status": "error",
                    "elapsed_s": elapsed_s,
                    "summary": str(exc),
                    "error": {"code": exc.code, "message": str(exc)},
                }
            )
            raise ToolError(str(exc), code=exc.code, http_status=exc.http_status) from exc
        except Exception as exc:
            elapsed_s = round(time.monotonic() - started, 3)
            tool.call_count += 1
            tool.last_status = "error"
            tool.last_called_at = ts
            tool.last_elapsed_s = elapsed_s
            self._history.append(
                {
                    "call_id": call_id,
                    "timestamp": ts,
                    "caller": caller,
                    "tool": tool.name,
                    "title": tool.title,
                    "kind": tool.kind,
                    "kind_label": TOOL_KIND_LABELS.get(tool.kind, tool.kind),
                    "source_module": tool.source_module,
                    "target_subsystem": tool.target_subsystem,
                    "arguments": cleaned_args,
                    "status": "error",
                    "elapsed_s": elapsed_s,
                    "summary": str(exc),
                    "error": {"code": "execution_error", "message": str(exc)},
                }
            )
            raise ToolError(f"Tool 执行异常: {exc}", code="execution_error", http_status=500) from exc
