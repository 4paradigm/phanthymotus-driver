"""TRON4 paired images. Keep raw uint16 depth separate from the colour projection."""

from __future__ import annotations

from io import BytesIO
import json
import time
import zipfile
import zlib

from fastapi import APIRouter, HTTPException
from fastapi.responses import Response
from PIL import Image

from .constants import CAMERA_ORDER


def depth_png(payload: bytes) -> bytes:
    expected = 640 * 480 * 2
    decoder = zlib.decompressobj()
    raw = decoder.decompress(payload, expected + 1)
    if len(raw) != expected or not decoder.eof:
        raise ValueError("Invalid depth length")
    out = BytesIO()
    Image.frombytes("I;16", (640, 480), raw).save(out, "PNG", compress_level=1)
    return out.getvalue()


def rgbd_routes(bridge) -> APIRouter:
    router = APIRouter(prefix="/rgbd")

    @router.get("/info")
    def info():
        return {"bridge": bridge.status(), "metadata": bridge.get_metadata()}

    @router.get("/{camera}/{kind}")
    def frame(camera: str, kind: str):
        if camera not in CAMERA_ORDER or kind not in {"pair", "depth.png", "capture.zip"}:
            raise HTTPException(404, "未知相机或格式")
        bridge.touch_monitor_lease(4)
        pair = bridge.latest_pair(camera)
        for _ in range(20):
            if pair is not None:
                break
            time.sleep(0.05)
            pair = bridge.latest_pair(camera)
        if pair is None:
            raise HTTPException(503, "等待新鲜 RGBD 帧")
        (rgb_ns, w, h, jpeg, _), (depth_ns, compressed, received) = pair
        headers = {
            "X-RGB-Ns": str(rgb_ns),
            "X-Depth-Ns": str(depth_ns),
            "X-RGB-Length": str(len(jpeg)),
            "X-Age-Ms": str(round((time.monotonic() - received) * 1000)),
        }
        if kind == "pair":
            return Response(jpeg + compressed, media_type="application/octet-stream", headers=headers)
        try:
            png = depth_png(compressed)
        except (zlib.error, ValueError):
            raise HTTPException(502, "深度帧损坏") from None
        if kind == "depth.png":
            return Response(png, media_type="image/png", headers=headers)
        meta = dict(
            camera=camera,
            rgb_ns=str(rgb_ns),
            depth_ns=str(depth_ns),
            rgb_size=[w, h],
            depth_size=[640, 480],
            depth_unit="mm",
            invalid=0,
            aligned=False,
            calibration=((bridge.get_metadata() or {}).get("cameras") or {}).get(camera),
        )
        output = BytesIO()
        with zipfile.ZipFile(output, "w") as archive:
            archive.writestr("rgb.jpg", jpeg)
            archive.writestr("depth.png", png)
            archive.writestr("camera.json", json.dumps(meta, indent=2))
        headers["Content-Disposition"] = f'attachment; filename="{camera}-{rgb_ns}.zip"'
        return Response(output.getvalue(), media_type="application/zip", headers=headers)

    return router
