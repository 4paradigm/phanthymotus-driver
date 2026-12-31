"""Write the observation, projected contacts, result and a self-contained replay."""

import base64
import json
from pathlib import Path

import cv2
import numpy as np

from .kinematics import ORIGINS, TCP
from .scene import point_cloud

ROOT = Path(__file__).parent


def _number(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def overlay(frame, result):
    image = cv2.cvtColor(frame["rgb"], cv2.COLOR_RGB2BGR)
    mask = frame["mask"].astype(np.uint8)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(image, contours, -1, (50, 72, 110), 1, cv2.LINE_AA)
    transform = frame["base_from_camera"]

    def project(xyz):
        camera = transform[:3, :3].T @ (xyz - transform[:3, 3])
        uv = frame["K"] @ camera
        if uv[2] <= 0 or max(abs(uv[:2] / uv[2])) > 1e6:
            raise ValueError("Projection outside the offline camera model")
        return tuple(np.rint(uv[:2] / uv[2]).astype(int))

    line = cv2.LINE_AA
    if result["selected"] is not None:
        item = result["candidates"][result["selected"]]
        left, right = map(project, item["contacts_mm"])
        goal, pre = project(item["tcp_mm"]), project(item["pregrasp_mm"])
        cv2.line(image, left, right, (255, 255, 255), 5, line)
        cv2.line(image, left, right, (213, 59, 117), 2, line)
        for point in (left, right):
            cv2.circle(image, point, 5, (255, 255, 255), -1, line)
            cv2.circle(image, point, 3, (213, 59, 117), -1, line)
        if np.linalg.norm(np.subtract(pre, goal)) > 8:
            cv2.arrowedLine(image, pre, goal, (105, 115, 0), 3, line, tipLength=0.2)
        cv2.circle(image, goal, 4, (70, 62, 26), -1, line)
        cv2.circle(image, goal, 2, (255, 255, 255), -1, line)
    return image


def save_case(folder, frame, result):
    folder.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(folder / "scene.npz", **frame)
    text = json.dumps(result, default=_number, ensure_ascii=False, allow_nan=False, indent=2)
    (folder / "plan.json").write_text(text + "\n", encoding="utf-8")
    image = overlay(frame, result)
    (folder / "overlay.png").write_bytes(cv2.imencode(".png", image)[1].tobytes())
    return {"name": folder.name, "plan": result, **view_data(frame, image)}


def view_data(frame, image):
    x, y, w, h = cv2.boundingRect(frame["mask"].astype(np.uint8))
    scale = max(1.0, max(w, h) / 100.0)
    crop = cv2.getRectSubPix(image, (round(280 * scale), round(138 * scale)), (x + w / 2, y + h / 2))
    data = base64.b64encode(cv2.imencode(".png", crop)[1]).decode("ascii")
    cloud, mask = point_cloud(frame)
    sample = cloud[mask][:: max(1, int(np.ceil(mask.sum() / 2500)))]
    return {
        "overlay": "data:image/png;base64," + data,
        "points": sample.round(2),
    }


def save_viewer(folder, records):
    resources = {
        "cases": records,
        "origins": ORIGINS,
        "tcp": TCP,
        "mesh": json.loads((ROOT / "arm_display.json").read_text(encoding="utf-8")),
    }
    data = json.dumps(resources, default=_number, allow_nan=False, separators=(",", ":"))
    license_text = (ROOT.parent / "resource/LICENSE.piper_ros").read_text(encoding="utf-8")
    page = (ROOT / "viewer.html").read_text(encoding="utf-8")
    page = page.replace("/* LICENSE */", "/* " + license_text + " */")
    page = page.replace("/* RENDERER */", (ROOT / "render.js").read_text(encoding="utf-8"))
    page = page.replace("/* CONTROLS */", (ROOT / "viewer.js").read_text(encoding="utf-8"))
    page = page.replace("/* DATA */", data.replace("<", "\\u003c"))
    (folder / "index.html").write_text(page, encoding="utf-8")
