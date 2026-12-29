"""Pure-Pillow visual prompting & rehearsal overlay renderers for RUA perception tools."""

from __future__ import annotations

import io
import math
from typing import Optional, Sequence, Tuple

from PIL import Image, ImageDraw

OVERLAY_JPEG_QUALITY = 90


def _open_rgb(jpeg_bytes: bytes) -> Image.Image:
    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        return img.convert("RGB")


def _encode_jpeg(img: Image.Image) -> Tuple[bytes, Tuple[int, int]]:
    buf = io.BytesIO()
    rgb = img.convert("RGB")
    rgb.save(buf, format="JPEG", quality=OVERLAY_JPEG_QUALITY)
    return buf.getvalue(), rgb.size


def _draw_pill_label(
    draw: ImageDraw.ImageDraw,
    x: float,
    y: float,
    text: str,
    *,
    bg: Tuple[int, int, int, int] = (15, 23, 42, 205),
    fg: Tuple[int, int, int, int] = (255, 255, 255, 255),
    img_w: int = 640,
    img_h: int = 480,
) -> None:
    bbox = draw.textbbox((0, 0), text)
    tw = max(1, bbox[2] - bbox[0])
    th = max(1, bbox[3] - bbox[1])
    pad_x, pad_y = 4, 2
    rx = max(2, min(img_w - tw - pad_x * 2 - 2, int(round(x))))
    ry = max(2, min(img_h - th - pad_y * 2 - 2, int(round(y))))
    draw.rectangle([rx, ry, rx + tw + pad_x * 2, ry + th + pad_y * 2], fill=bg)
    draw.text((rx + pad_x, ry + pad_y), text, fill=fg)


def draw_coordinate_grid(
    jpeg_bytes: bytes,
    *,
    step: float = 0.1,
    show_center_crosshair: bool = False,
    bbox_norm: Optional[Tuple[float, float, float, float]] = None,
) -> Tuple[bytes, Tuple[int, int]]:
    """Overlay a normalized (u, v) coordinate grid in global image coordinates."""
    base = _open_rgb(jpeg_bytes).convert("RGBA")
    w, h = base.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    if bbox_norm is not None:
        x1, y1, x2, y2 = (float(v) for v in bbox_norm)
    else:
        x1, y1, x2, y2 = 0.0, 0.0, 1.0, 1.0
    span_x = max(1e-6, x2 - x1)
    span_y = max(1e-6, y2 - y1)

    step = max(0.02, min(0.25, float(step)))
    use_two_decimals = (step < 0.095) and (max(span_x, span_y) < 0.65)
    min_label_gap_px = 42 if use_two_decimals else 34

    def _fmt_coord(val: float) -> str:
        if use_two_decimals:
            return f"{val:.2f}"
        return f"{val:.1f}"

    def _iter_ticks(lo: float, hi: float, s: float):
        start_idx = math.floor(lo / s) + 1
        end_idx = math.ceil(hi / s) - 1
        for idx in range(start_idx, end_idx + 1):
            val = round(idx * s, 4)
            if lo + 1e-5 < val < hi - 1e-5:
                yield val

    # Vertical lines (u)
    last_label_x = -999
    for u_val in _iter_ticks(x1, x2, step):
        frac_x = (u_val - x1) / span_x
        px = int(round(frac_x * w))
        is_tenth = abs(round(u_val * 10) - u_val * 10) < 1e-3
        is_major = (abs(round(u_val * 5) - u_val * 5) < 1e-3 or abs(u_val - 0.5) < 1e-3) if step >= 0.05 else is_tenth
        line_color = (250, 204, 21, 145) if is_major else ((255, 255, 255, 95) if is_tenth else (255, 255, 255, 55))
        draw.line([(px, 0), (px, h)], fill=line_color, width=1)
        should_label = (use_two_decimals or is_tenth or step >= 0.095) and (px - last_label_x >= min_label_gap_px)
        if should_label and 14 <= px <= w - 28:
            _draw_pill_label(draw, px - 14, 3, _fmt_coord(u_val), bg=(15, 23, 42, 185), img_w=w, img_h=h)
            last_label_x = px

    # Horizontal lines (v)
    last_label_y = -999
    for v_val in _iter_ticks(y1, y2, step):
        frac_y = (v_val - y1) / span_y
        py = int(round(frac_y * h))
        is_tenth = abs(round(v_val * 10) - v_val * 10) < 1e-3
        is_major = (abs(round(v_val * 5) - v_val * 5) < 1e-3 or abs(v_val - 0.5) < 1e-3) if step >= 0.05 else is_tenth
        line_color = (250, 204, 21, 145) if is_major else ((255, 255, 255, 95) if is_tenth else (255, 255, 255, 55))
        draw.line([(0, py), (w, py)], fill=line_color, width=1)
        should_label = (use_two_decimals or is_tenth or step >= 0.095) and (py - last_label_y >= 24)
        if should_label and 20 <= py <= h - 22:
            _draw_pill_label(draw, 3, py - 7, _fmt_coord(v_val), bg=(15, 23, 42, 185), img_w=w, img_h=h)
            last_label_y = py

    if show_center_crosshair:
        cx, cy = w // 2, h // 2
        draw.line([(cx - 12, cy), (cx + 12, cy)], fill=(34, 211, 238, 180), width=2)
        draw.line([(cx, cy - 12), (cx, cy + 12)], fill=(34, 211, 238, 180), width=2)

    footer = "global u->right v->down" if bbox_norm is not None else "u->right v->down"
    _draw_pill_label(draw, w - 155, h - 20, footer, bg=(15, 23, 42, 185), img_w=w, img_h=h)
    composed = Image.alpha_composite(base, overlay)
    return _encode_jpeg(composed)


def draw_roi_overlay(
    jpeg_bytes: bytes,
    *,
    annotate_grid: bool = False,
    bbox_norm: Optional[Tuple[float, float, float, float]] = None,
    min_long_edge: int = 480,
) -> Tuple[bytes, Tuple[int, int]]:
    """Upscale tiny ROI crops for crisp VLM readability and optionally overlay a global (u, v) grid."""
    img = _open_rgb(jpeg_bytes)
    w, h = img.size
    long_edge = max(w, h)
    if 0 < long_edge < min_long_edge:
        scale = min(6.0, float(min_long_edge) / float(long_edge))
        new_w = min(960, max(1, int(round(w * scale))))
        new_h = min(960, max(1, int(round(h * scale))))
        img = img.resize((new_w, new_h), Image.Resampling.LANCZOS)

    encoded, dims = _encode_jpeg(img)
    if not annotate_grid:
        return encoded, dims

    if bbox_norm is not None:
        span = max(float(bbox_norm[2]) - float(bbox_norm[0]), float(bbox_norm[3]) - float(bbox_norm[1]))
        grid_step = 0.05 if span <= 0.35 else 0.1
    else:
        grid_step = 0.1
    return draw_coordinate_grid(encoded, step=grid_step, show_center_crosshair=False, bbox_norm=bbox_norm)


def draw_point_marker(
    jpeg_bytes: bytes,
    u: float,
    v: float,
    *,
    label: str = "",
) -> Tuple[bytes, Tuple[int, int]]:
    """Mark a queried pixel (u, v) on the camera image with a bright crosshair & 3D caption."""
    base = _open_rgb(jpeg_bytes).convert("RGBA")
    w, h = base.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    px = int(round(float(u) * w))
    py = int(round(float(v) * h))

    draw.ellipse([px - 10, py - 10, px + 10, py + 10], outline=(239, 68, 68, 245), width=3)
    draw.line([(px - 18, py), (px + 18, py)], fill=(250, 204, 21, 245), width=2)
    draw.line([(px, py - 18), (px, py + 18)], fill=(250, 204, 21, 245), width=2)
    if label:
        _draw_pill_label(draw, px + 14, py - 16, label, bg=(185, 28, 28, 225), img_w=w, img_h=h)
    composed = Image.alpha_composite(base, overlay)
    return _encode_jpeg(composed)


def draw_rehearsal_overlay(
    jpeg_bytes: bytes,
    *,
    cur_px: Sequence[float],
    tgt_px: Sequence[float],
    cur_label: str = "NOW",
    tgt_label: str = "TARGET",
    jaw_bar_px: Optional[Tuple[Sequence[float], Sequence[float]]] = None,
) -> Tuple[bytes, Tuple[int, int]]:
    """Draw World-Action-Rehearsal preview: current TCP (blue) -> predicted target TCP (green) + jaw span."""
    base = _open_rgb(jpeg_bytes).convert("RGBA")
    w, h = base.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    cx, cy = float(cur_px[0]), float(cur_px[1])
    tx, ty = float(tgt_px[0]), float(tgt_px[1])

    # Motion vector arrow from current TCP to target TCP
    dist = math.hypot(tx - cx, ty - cy)
    if dist >= 3.0:
        draw.line([(cx, cy), (tx, ty)], fill=(250, 204, 21, 235), width=3)
        ux, uy = (tx - cx) / dist, (ty - cy) / dist
        ah = min(14.0, dist * 0.4)
        bx, by = tx - ux * ah, ty - uy * ah
        px_v, py_v = -uy * (ah * 0.55), ux * (ah * 0.55)
        draw.polygon([(tx, ty), (bx + px_v, by + py_v), (bx - px_v, by - py_v)], fill=(250, 204, 21, 240))

    # Predicted jaw opening bar (projected two finger positions)
    if jaw_bar_px is not None:
        p1, p2 = jaw_bar_px
        draw.line([(float(p1[0]), float(p1[1])), (float(p2[0]), float(p2[1]))], fill=(34, 197, 94, 240), width=4)
        for fp in (p1, p2):
            fx, fy = float(fp[0]), float(fp[1])
            draw.ellipse([fx - 5, fy - 5, fx + 5, fy + 5], fill=(22, 163, 74, 245), outline=(255, 255, 255, 240), width=2)

    # Current TCP marker (blue ring)
    draw.ellipse([cx - 8, cy - 8, cx + 8, cy + 8], outline=(59, 130, 246, 245), width=3)
    _draw_pill_label(draw, cx + 10, cy + 6, cur_label, bg=(29, 78, 216, 220), img_w=w, img_h=h)

    # Target TCP marker (bright green crosshair + bullseye)
    draw.ellipse([tx - 9, ty - 9, tx + 9, ty + 9], outline=(34, 197, 94, 250), width=3)
    draw.line([(tx - 15, ty), (tx + 15, ty)], fill=(34, 197, 94, 245), width=2)
    draw.line([(tx, ty - 15), (tx, ty + 15)], fill=(34, 197, 94, 245), width=2)
    _draw_pill_label(draw, tx + 12, ty - 22, tgt_label, bg=(21, 128, 61, 230), img_w=w, img_h=h)

    _draw_pill_label(draw, 8, h - 22, "REHEARSAL PREVIEW (NO MOTION SENT)", bg=(15, 23, 42, 205), img_w=w, img_h=h)
    composed = Image.alpha_composite(base, overlay)
    return _encode_jpeg(composed)
