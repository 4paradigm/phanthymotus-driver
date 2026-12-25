"""3-stage context engineering for RUA:

Stage 1 — Cache-Friendly Batched Visual Window (recent image window + batch eviction + keyframe pinning).
Stage 2 — Observation Masking (keep recent tool results & robot states verbatim, mask older rounds in batches).
Stage 3 — Macro Auto-Compaction (clean summarization boundary selection & bounded transcript).
"""

from __future__ import annotations

import base64
import json
import re
from typing import Any, Dict, List, Optional, Set, Tuple

from .store import AgentStore

_PREVIEW_DIM_RE = re.compile(r"\b(\d{2,5})x(\d{2,5})\b")

# Keys pruned from older historical tool results (latest N tool results remain verbatim).
_OLD_TOOL_DROP_KEYS = frozenset(
    {
        "axes_in_reference",
        "quaternion_xyzw",
        "frame",
        "tcp_frame",
        "position_m",
        "post_state",
        "steps",
        "unit_notes",
    }
)


def _slim_json_value(value: Any, depth: int = 0) -> Any:
    if value is None or isinstance(value, (bool, int)):
        return value
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, str):
        return value if len(value) <= 120 else value[:117] + "..."
    if isinstance(value, list):
        if len(value) <= 6 and all(isinstance(x, (int, float, bool)) for x in value):
            return [round(x, 2) if isinstance(x, float) else x for x in value]
        if len(value) <= 4 and all(isinstance(x, str) and len(x) <= 32 for x in value):
            return list(value)
        return None
    if isinstance(value, dict):
        if depth >= 3:
            return None
        if value and all(isinstance(v, list) for v in value.values()):
            return None
        out: Dict[str, Any] = {}
        for k, v in value.items():
            if k in _OLD_TOOL_DROP_KEYS:
                continue
            sv = _slim_json_value(v, depth + 1)
            if sv is None or sv == {} or sv == []:
                continue
            out[k] = sv
        return out or None
    return None


def slim_tool_result_payload(result: Any, *, max_chars: int = 480) -> str:
    """Compact an older tool-result dict/string into valid minimal JSON preserving key evidence."""
    if isinstance(result, str):
        stripped = result.strip()
        if stripped.startswith("{") and stripped.endswith("}"):
            try:
                result = json.loads(stripped)
            except ValueError:
                return stripped if len(stripped) <= max_chars else stripped[:max_chars] + "...(已精简)"
        else:
            return stripped if len(stripped) <= max_chars else stripped[:max_chars] + "...(已精简)"

    if isinstance(result, dict):
        slim = _slim_json_value(result, depth=0) or {}
        dumped = json.dumps(slim, ensure_ascii=False, separators=(",", ":"))
        if len(dumped) <= max_chars:
            return dumped
        # Keep valid JSON even when diagnostics crowd out the physical evidence.
        data = slim.get("data")
        if isinstance(data, dict) and isinstance(data.get("verification"), dict):
            check = data["verification"]
            slim["data"] = {"verification": {k: check[k] for k in ("status", "reason") if k in check}}
        priority = (
            "status",
            "data",
            "contact_likely",
            "measured_opening_mm",
            "target_reached",
            "settled",
            "failure_reason",
            "aborted_at",
            "message",
        )
        kept: Dict[str, Any] = {}
        for key in (*priority, *(key for key in slim if key not in priority)):
            if key in slim:
                candidate = {**kept, key: slim[key]}
                if len(json.dumps(candidate, ensure_ascii=False, separators=(",", ":"))) <= max_chars:
                    kept = candidate
        return json.dumps(kept, ensure_ascii=False, separators=(",", ":"))

    text = json.dumps(result, ensure_ascii=False)
    return text if len(text) <= max_chars else text[:max_chars] + "...(已精简)"


def slim_robot_state_summary(state: Dict[str, Any]) -> str:
    """One-line compact state summary for older turns (respects optional TCP / gripper / head)."""
    if not state.get("connected"):
        return "[历史机械臂状态: 离线]"
    parts = ["[历史状态摘要]"]
    for label, arm in (("左", state.get("left_arm") or {}), ("右", state.get("right_arm") or {})):
        if arm.get("tcp_mm") is not None:
            down = f" 下倾{arm['pointing_down_deg']}°" if arm.get("pointing_down_deg") is not None else ""
            parts.append(f"{label}TCP={arm['tcp_mm']}mm{down}")
        if arm.get("gripper_mm") is not None:
            parts.append(f"{label}爪={arm['gripper_mm']}mm")
    head = state.get("head") or {}
    if head:
        parts.append(f"头=({head.get('pitch_deg')}°, {head.get('yaw_deg')}°)")
    return " ".join(parts)


def _extract_image_refs(msg: Dict[str, Any]) -> List[Dict[str, Any]]:
    refs: List[Dict[str, Any]] = []
    for block in msg.get("blocks") or []:
        btype = block.get("type")
        if btype == "image_ref":
            refs.append(block)
        elif btype == "tool_result":
            for img in block.get("images") or []:
                if isinstance(img, dict) and img.get("type") == "image_ref":
                    refs.append(img)
    return refs


def _find_gripper_close_keyframes_in_evicted(
    messages: List[Dict[str, Any]],
    img_entries: List[Tuple[int, List[Dict[str, Any]]]],
    evicted_positions: List[int],
) -> List[Tuple[int, int]]:
    """Find the most recent gripper-close event inside the evicted region and pin its before/after wrist frame.

    Because `evicted_positions` only changes on batch-eviction boundaries, the returned keyframe set stays
    byte-identical across all consecutive turns between batch evictions (preserving Prompt Caching).
    """
    if not evicted_positions:
        return []
    evicted_set = set(evicted_positions)
    for pos in reversed(evicted_positions):
        msg_idx, refs = img_entries[pos]
        msg = messages[msg_idx]
        for block in msg.get("blocks") or []:
            if block.get("type") != "tool_result":
                continue
            tname = str(block.get("tool_name") or "")
            res = block.get("result")
            if not isinstance(res, dict):
                continue
            if tname == "pick_top_down" and "contact_likely" in res:
                side = res.get("arm")
                # The composite can return both bottom and post-lift images in the same row.
                pair = [
                    (msg_idx, k)
                    for k, r in enumerate(refs)
                    if r.get("key") == f"pick_bottom_{side}" or r.get("camera") == f"{side}_wrist"
                ]
                if pair:
                    return pair
            if tname not in ("control_left_gripper", "control_right_gripper"):
                continue
            target_mm = res.get("target_opening_mm")
            if not ((isinstance(target_mm, (int, float)) and target_mm <= 35.0) or res.get("contact_likely")):
                continue
            pref_cam = "left_wrist" if "left" in tname else "right_wrist"
            # Never substitute a grid, ROI, or the opposite wrist for a missing keyframe.
            pair = [
                (img_entries[i][0], k)
                for i in (pos - 1, pos)
                if i in evicted_set
                for k, r in enumerate(img_entries[i][1])
                if r.get("camera") == pref_cam
            ]
            if pair:
                return pair
    return []


def compute_image_retention_plan(
    messages: List[Dict[str, Any]],
    *,
    keep_recent_image_rounds: int = 4,
    image_evict_batch_rounds: int = 3,
    pin_initial_images: bool = True,
    pin_gripper_keyframes: bool = True,
) -> Tuple[Dict[int, Set[int]], Dict[str, int]]:
    """Stage 1: Cache-friendly batched visual window + embodied keyframe pinning."""
    img_entries: List[Tuple[int, List[Dict[str, Any]]]] = []
    # A new instruction may follow manual intervention. Never carry camera bytes across it,
    # even if the first capture of this instruction failed.
    active_turn = messages[-1].get("turn_index", 0) if messages else 0
    total_imgs = previous_rounds = 0
    for idx, msg in enumerate(messages):
        refs = _extract_image_refs(msg)
        total_imgs += len(refs)
        if refs and msg.get("turn_index", 0) == active_turn:
            img_entries.append((idx, refs))
        elif refs:
            previous_rounds += 1

    total_rounds = len(img_entries)
    batch = max(1, int(image_evict_batch_rounds))
    keep_recent = max(0, int(keep_recent_image_rounds))

    if total_rounds == 0:
        return {}, {
            "images_total": total_imgs,
            "images_kept": 0,
            "images_folded": total_imgs,
            "keyframe_images": 0,
            "image_rounds_total": previous_rounds,
            "image_rounds_kept": 0,
            "image_rounds_evicted": previous_rounds,
            "rounds_until_next_eviction": batch,
        }

    if keep_recent == 0:
        return {}, {
            "images_total": total_imgs,
            "images_kept": 0,
            "images_folded": total_imgs,
            "keyframe_images": 0,
            "image_rounds_total": previous_rounds + total_rounds,
            "image_rounds_kept": 0,
            "image_rounds_evicted": previous_rounds + total_rounds,
            "rounds_until_next_eviction": 0,
        }

    tail_start = max(0, total_rounds - keep_recent)
    first = messages[img_entries[0][0]]
    pin_initial_images = pin_initial_images and any(
        b.get("type") == "image_ref" for b in first.get("blocks", [])
    )
    has_initial_pin = bool(pin_initial_images and tail_start > 0)
    middle_start = 1 if has_initial_pin else 0
    middle_positions = list(range(middle_start, tail_start))

    excess = len(middle_positions)
    evict_count = (excess // batch) * batch
    evicted_positions = middle_positions[:evict_count]
    surviving_middle = middle_positions[evict_count:]

    base_before_middle = keep_recent + (1 if pin_initial_images else 0)
    if total_rounds <= base_before_middle:
        rounds_until_next = (base_before_middle - total_rounds) + batch
    else:
        rounds_until_next = batch - (excess % batch)

    kept_positions: List[int] = []
    if has_initial_pin:
        kept_positions.append(0)
    kept_positions.extend(surviving_middle)
    kept_positions.extend(range(tail_start, total_rounds))

    kept: Dict[int, Set[int]] = {}
    for pos in kept_positions:
        msg_idx, refs = img_entries[pos]
        kept[msg_idx] = set(range(len(refs)))

    kf_added = 0
    if pin_gripper_keyframes and evicted_positions:
        for m_i, p_i in _find_gripper_close_keyframes_in_evicted(messages, img_entries, evicted_positions):
            kept.setdefault(m_i, set()).add(p_i)
            kf_added += 1

    kept_count = sum(len(v) for v in kept.values())
    return kept, {
        "images_total": total_imgs,
        "images_kept": kept_count,
        "images_folded": max(0, total_imgs - kept_count),
        "keyframe_images": kf_added,
        "image_rounds_total": previous_rounds + total_rounds,
        "image_rounds_kept": len(kept_positions),
        "image_rounds_evicted": previous_rounds + len(evicted_positions),
        "rounds_until_next_eviction": rounds_until_next,
    }


def _cam_label(camera: str) -> str:
    return {
        "left_wrist": "左腕相机 (left_wrist)",
        "head": "头部相机 (head)",
        "right_wrist": "右腕相机 (right_wrist)",
    }.get(camera, camera)


def verification_text(block: Dict[str, Any]) -> str:
    check = block.get("verification")
    if not check:
        return ""
    return f"[动作验收 · {block.get('tool_name')}] {check['status']}，{check['reason'][:360]}"


def build_anthropic_messages(
    active_messages: List[Dict[str, Any]],
    *,
    summary: str,
    store: Optional[AgentStore],
    keep_recent_image_rounds: int = 4,
    image_evict_batch_rounds: int = 3,
    pin_initial_images: bool = True,
    pin_gripper_keyframes: bool = True,
    enable_observation_masking: bool = True,
    observation_mask_keep_rounds: int = 5,
    prompt_caching: bool = True,
    redact_images_for_preview: bool = False,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Build valid Anthropic `/v1/messages` list with 3-stage context hygiene (never mutates DB rows)."""
    retention_plan, img_stats = compute_image_retention_plan(
        active_messages,
        keep_recent_image_rounds=keep_recent_image_rounds,
        image_evict_batch_rounds=image_evict_batch_rounds,
        pin_initial_images=pin_initial_images,
        pin_gripper_keyframes=pin_gripper_keyframes,
    )

    # Stage 2: Observation Masking. Keep the latest observation messages verbatim; mask older ones
    # in prompt-cache-aligned batches so prefix stability matches Stage 1 visual eviction.
    obs_msg_indices = [
        i
        for i, m in enumerate(active_messages)
        if any(b.get("type") in ("tool_result", "robot_state") for b in (m.get("blocks") or []))
    ]
    masked_obs_indices: Set[int] = set()
    keep_obs = max(1, int(observation_mask_keep_rounds))
    if enable_observation_masking and len(obs_msg_indices) > keep_obs:
        excess_obs = len(obs_msg_indices) - keep_obs
        obs_batch = max(1, int(image_evict_batch_rounds)) if prompt_caching else 1
        mask_count = (excess_obs // obs_batch) * obs_batch
        if mask_count > 0:
            masked_obs_indices = set(obs_msg_indices[:mask_count])

    last_turn_index = max((int(m.get("turn_index") or 0) for m in active_messages), default=0)
    last_action = max(
        (
            i
            for i, m in enumerate(active_messages)
            if any(
                b.get("type") == "tool_result" and ("post_state" in b or "verification" in b)
                for b in m.get("blocks", [])
            )
        ),
        default=-1,
    )

    def _encode_image_ref(ref: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        if redact_images_for_preview:
            return {
                "type": "image",
                "source": {
                    "type": "base64",
                    "media_type": ref.get("media_type", "image/jpeg"),
                    "data": f"<base64 {ref.get('camera')} {ref.get('width')}x{ref.get('height')} {ref.get('bytes')}B>",
                },
            }
        if store is None:
            return None
        raw = store.load_observation_bytes(str(ref.get("obs_id", "")), str(ref.get("camera", "")))
        if not raw:
            return None
        return {
            "type": "image",
            "source": {
                "type": "base64",
                "media_type": ref.get("media_type", "image/jpeg"),
                "data": base64.b64encode(raw).decode("ascii"),
            },
        }

    wire: List[Dict[str, Any]] = []

    if summary.strip():
        wire.append(
            {
                "role": "user",
                "content": [
                    {
                        "type": "text",
                        "text": (
                            "[历史对话压缩摘要 — 仅供参考；当前最新机械臂实时状态与最新相机图像具有最高优先级]\n"
                            + summary.strip()
                        ),
                    }
                ],
            }
        )
        first_active_role = next((m.get("role") for m in active_messages if m.get("role") in ("user", "assistant")), None)
        if first_active_role != "assistant":
            wire.append(
                {
                    "role": "assistant",
                    "content": [{"type": "text", "text": "已了解历史摘要，我将基于当前最新实时状态与画面继续执行。"}],
                }
            )

    for idx, msg in enumerate(active_messages):
        role = msg.get("role")
        if role not in ("user", "assistant"):
            continue
        blocks = msg.get("blocks") or []
        keep_img_positions = retention_plan.get(idx, set())
        img_cursor = 0
        out_blocks: List[Dict[str, Any]] = []
        is_current_turn = int(msg.get("turn_index") or 0) == last_turn_index
        historical = not is_current_turn or idx < last_action
        label = ("历史 · " if historical else "") + f"#{msg.get('seq', idx + 1)}"

        if role == "assistant":
            for b in blocks:
                btype = b.get("type")
                if btype == "thinking":
                    if is_current_turn and b.get("signature"):
                        out_blocks.append(
                            {
                                "type": "thinking",
                                "thinking": str(b.get("thinking") or ""),
                                "signature": str(b.get("signature") or ""),
                            }
                        )
                elif btype == "redacted_thinking":
                    if is_current_turn and b.get("data"):
                        out_blocks.append({"type": "redacted_thinking", "data": b["data"]})
                elif btype == "text":
                    txt = str(b.get("text") or "")
                    if txt:
                        out_blocks.append({"type": "text", "text": txt})
                elif btype == "tool_use":
                    out_blocks.append(
                        {
                            "type": "tool_use",
                            "id": str(b.get("id") or ""),
                            "name": str(b.get("name") or ""),
                            "input": b.get("input") if isinstance(b.get("input"), dict) else {},
                        }
                    )
        else:
            keep_full_obs = idx not in masked_obs_indices
            folded_cams: List[str] = []

            for b in blocks:
                btype = b.get("type")
                if btype == "text":
                    txt = str(b.get("text") or "")
                    if txt:
                        if not is_current_turn:
                            txt = f"[历史指令 #{msg.get('seq', idx + 1)}]\n" + txt
                        out_blocks.append({"type": "text", "text": txt})
                elif btype == "robot_state":
                    state_data = b.get("state") or {}
                    if keep_full_obs:
                        state_txt = f"[{label} 指令开始时机械臂状态]\n" + json.dumps(
                            state_data, ensure_ascii=False, separators=(",", ":")
                        )
                    else:
                        state_txt = slim_robot_state_summary(state_data)
                    out_blocks.append({"type": "text", "text": state_txt})
                elif btype == "image_ref":
                    pos = img_cursor
                    img_cursor += 1
                    if pos in keep_img_positions:
                        encoded = _encode_image_ref(b)
                        if encoded is not None:
                            out_blocks.append(
                                {"type": "text", "text": f"[{label} 初始画面 · {_cam_label(str(b.get('camera')))}]"}
                            )
                            out_blocks.append(encoded)
                        else:
                            folded_cams.append(str(b.get("camera") or "image"))
                    else:
                        folded_cams.append(str(b.get("camera") or "image"))
                elif btype == "tool_result":
                    tool_use_id = str(b.get("tool_use_id") or "")
                    is_error = bool(b.get("is_error", False))
                    raw_res = b.get("result")
                    if keep_full_obs:
                        res_text = (
                            raw_res
                            if isinstance(raw_res, str)
                            else json.dumps(raw_res, ensure_ascii=False, separators=(",", ":"))
                        )
                    else:
                        res_text = slim_tool_result_payload(raw_res)

                    tr_content: List[Dict[str, Any]] = [{"type": "text", "text": res_text}]
                    if historical:
                        tr_content.append({"type": "text", "text": f"[{label} 该回执不能用作当前定位]"})
                    if check := verification_text(b):
                        tr_content.append({"type": "text", "text": check})

                    post_state = b.get("post_state")
                    if isinstance(post_state, dict):
                        if keep_full_obs:
                            tr_content.append(
                                {
                                    "type": "text",
                                    "text": f"[{label} 动作后机械臂状态]\n"
                                    + json.dumps(post_state, ensure_ascii=False, separators=(",", ":")),
                                }
                            )
                        else:
                            tr_content.append({"type": "text", "text": slim_robot_state_summary(post_state)})

                    tr_folded: List[str] = []
                    # Anthropic /v1/messages requires `tool_result.content` to contain ONLY text blocks
                    # when `is_error` is True. Keep accompanying images as sibling blocks immediately after.
                    error_sibling_imgs: List[Dict[str, Any]] = []
                    for img in b.get("images") or []:
                        pos = img_cursor
                        img_cursor += 1
                        if pos in keep_img_positions:
                            encoded = _encode_image_ref(img)
                            if encoded is not None:
                                img_title = str(img.get("label") or _cam_label(str(img.get("camera"))))
                                target_list = error_sibling_imgs if is_error else tr_content
                                source = "工具图" if img.get("camera") == "tool" else "动作后画面"
                                target_list.append({"type": "text", "text": f"[{label} {source} · {img_title}]"})
                                target_list.append(encoded)
                            else:
                                tr_folded.append(str(img.get("label") or img.get("camera") or "image"))
                        else:
                            tr_folded.append(str(img.get("label") or img.get("camera") or "image"))
                    if tr_folded:
                        tr_content.append(
                            {"type": "text", "text": f"（已折叠 {len(tr_folded)} 张历史图片: {', '.join(tr_folded)}）"}
                        )

                    tr_block: Dict[str, Any] = {
                        "type": "tool_result",
                        "tool_use_id": tool_use_id,
                        "content": tr_content,
                    }
                    if is_error:
                        tr_block["is_error"] = True
                    out_blocks.append(tr_block)
                    if error_sibling_imgs:
                        out_blocks.extend(error_sibling_imgs)

            if folded_cams:
                out_blocks.append(
                    {"type": "text", "text": f"（已折叠 {len(folded_cams)} 张历史图片: {', '.join(folded_cams)}）"}
                )

        if not out_blocks:
            continue

        if wire and wire[-1]["role"] == role:
            wire[-1]["content"].extend(out_blocks)
        else:
            wire.append({"role": role, "content": out_blocks})

    wire = _enforce_anthropic_message_invariants(wire)

    if prompt_caching and len(wire) >= 3:
        for candidate in reversed(wire[:-1]):
            if candidate["role"] == "user" and candidate["content"]:
                last_blk = candidate["content"][-1]
                if isinstance(last_blk, dict) and last_blk.get("type") in ("text", "tool_result"):
                    candidate["content"][-1] = {**last_blk, "cache_control": {"type": "ephemeral"}}
                break

    stats = {
        **img_stats,
        "obs_rounds_total": len(obs_msg_indices),
        "masked_obs_rounds": len(masked_obs_indices),
        "active_messages": len(active_messages),
        "wire_messages": len(wire),
        "has_summary": bool(summary.strip()),
    }
    return wire, stats


def _enforce_anthropic_message_invariants(wire: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Guarantee Anthropic Messages API rules: starts with user, alternates roles, every tool_use paired."""
    if not wire:
        return []

    while wire and wire[0]["role"] != "user":
        wire.pop(0)

    cleaned: List[Dict[str, Any]] = []
    for msg in wire:
        role = msg["role"]
        blocks = list(msg["content"])

        if role == "user":
            prev_tool_ids: Set[str] = set()
            if cleaned and cleaned[-1]["role"] == "assistant":
                prev_tool_ids = {
                    b["id"]
                    for b in cleaned[-1]["content"]
                    if isinstance(b, dict) and b.get("type") == "tool_use" and b.get("id")
                }

            tool_results = []
            others = []
            seen_ids: Set[str] = set()
            for b in blocks:
                if b.get("type") == "tool_result":
                    tid = b.get("tool_use_id", "")
                    if tid in prev_tool_ids and tid not in seen_ids:
                        tool_results.append(b)
                        seen_ids.add(tid)
                    else:
                        others.append({"type": "text", "text": f"[历史工具结果 {tid}]"})
                else:
                    others.append(b)

            for missing_tid in prev_tool_ids - seen_ids:
                tool_results.append(
                    {
                        "type": "tool_result",
                        "tool_use_id": missing_tid,
                        "content": [{"type": "text", "text": "（该次调用已被用户中断）"}],
                        "is_error": True,
                    }
                )

            ordered = tool_results + others
            if not ordered:
                continue
            if cleaned and cleaned[-1]["role"] == "user":
                cleaned[-1]["content"].extend(ordered)
            else:
                cleaned.append({"role": "user", "content": ordered})
        else:
            if cleaned and cleaned[-1]["role"] == "assistant":
                cleaned[-1]["content"].extend(blocks)
            else:
                cleaned.append({"role": "assistant", "content": blocks})

    return cleaned


def estimate_context_tokens(
    system_prompt: str,
    tools: List[Dict[str, Any]],
    wire_messages: List[Dict[str, Any]],
) -> int:
    """Fast local heuristic token estimate (UTF-8 CJK/JSON text + image token budget)."""
    text_chars = len(system_prompt or "")
    text_chars += len(json.dumps(tools or [], ensure_ascii=False))
    image_tokens = 0

    def _walk(blocks: Any) -> None:
        nonlocal text_chars, image_tokens
        if isinstance(blocks, str):
            text_chars += len(blocks)
            return
        if not isinstance(blocks, list):
            return
        for b in blocks:
            if not isinstance(b, dict):
                continue
            btype = b.get("type")
            if btype == "text":
                text_chars += len(str(b.get("text") or ""))
            elif btype == "thinking":
                text_chars += len(str(b.get("thinking") or ""))
            elif btype == "tool_use":
                text_chars += len(str(b.get("name") or "")) + len(json.dumps(b.get("input") or {}, ensure_ascii=False))
            elif btype == "tool_result":
                _walk(b.get("content"))
            elif btype == "image":
                src = b.get("source") or {}
                data_str = str(src.get("data") or "")
                if data_str.startswith("<base64 "):
                    m = _PREVIEW_DIM_RE.search(data_str)
                    if m:
                        w, h = int(m.group(1)), int(m.group(2))
                        image_tokens += max(200, min(1600, (w * h) // 750))
                    else:
                        image_tokens += 1200
                else:
                    image_tokens += 450 if len(data_str) < 30000 else 1250

    for msg in wire_messages:
        _walk(msg.get("content"))

    return int(text_chars / 2.6) + image_tokens


def find_compaction_split(
    active_messages: List[Dict[str, Any]],
    keep_recent: int,
    *,
    allow_nearest: bool = False,
) -> Optional[Tuple[List[Dict[str, Any]], int]]:
    """Find a clean cut index splitting older messages to summarize from recent verbatim ones.

    Never splits in the middle of an assistant(tool_use) -> user(tool_result) pair.
    """
    n = len(active_messages)
    keep = max(2, int(keep_recent))
    if n <= 3:
        return None
    if n <= keep and not allow_nearest:
        return None

    target_cut = max(2, min(n - 2, n - keep))
    chosen_cut: Optional[int] = None

    def _is_clean_user_boundary(idx: int) -> bool:
        m = active_messages[idx]
        return m.get("role") == "user" and not any(b.get("type") == "tool_result" for b in (m.get("blocks") or []))

    def _is_clean_assistant_boundary(idx: int) -> bool:
        return active_messages[idx - 1].get("role") == "user" and active_messages[idx].get("role") == "assistant"

    for cut in range(target_cut, 1, -1):
        if _is_clean_user_boundary(cut):
            chosen_cut = cut
            break

    if chosen_cut is None and allow_nearest:
        for cut in range(target_cut + 1, n - 1):
            if _is_clean_user_boundary(cut):
                chosen_cut = cut
                break

    if chosen_cut is None:
        for cut in range(target_cut, 1, -1):
            if _is_clean_assistant_boundary(cut):
                chosen_cut = cut
                break
    if chosen_cut is None and allow_nearest:
        for cut in range(target_cut + 1, n - 1):
            if _is_clean_assistant_boundary(cut):
                chosen_cut = cut
                break

    if chosen_cut is None or chosen_cut < 2:
        return None

    old_msgs = active_messages[:chosen_cut]
    up_to_seq = int(old_msgs[-1]["seq"])
    return old_msgs, up_to_seq


def format_messages_for_compaction(old_messages: List[Dict[str, Any]], *, max_chars: int = 24000) -> str:
    """Serialize older messages into a concise text transcript for LLM compaction."""
    lines: List[str] = []
    for msg in old_messages:
        role = msg.get("role", "unknown")
        seq = msg.get("seq", 0)
        for b in msg.get("blocks") or []:
            btype = b.get("type")
            if btype == "text":
                txt = str(b.get("text") or "").strip()
                if txt:
                    cap = 600 if role == "user" else 400
                    lines.append(f"[#{seq} {role}] {txt[:cap]}")
            elif btype == "tool_use":
                args_str = json.dumps(b.get("input") or {}, ensure_ascii=False, separators=(",", ":"))
                lines.append(f"[#{seq} tool_call] {b.get('name')}({args_str[:240]})")
            elif btype == "tool_result":
                slim = slim_tool_result_payload(b.get("result"), max_chars=360)
                lines.append(f"[#{seq} tool_result:{b.get('tool_name', '')}] {slim}")
                if check := verification_text(b):
                    lines.append(check)
            elif btype == "robot_state":
                lines.append(f"[#{seq} state] {slim_robot_state_summary(b.get('state') or {})}")
    transcript = "\n".join(lines)
    if len(transcript) > max_chars:
        notice = "\n[中间记录超出摘要输入预算，已省略]\n"
        head = min(2400, max_chars // 4)
        tail = max_chars - head - len(notice)
        transcript = transcript[:head] + notice + transcript[-tail:] if tail > 0 else transcript[:max_chars]
    return transcript
