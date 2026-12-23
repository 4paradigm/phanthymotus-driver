"""Operator guidance on the existing image detail stream."""

import textwrap

import cv2
import numpy as np


def guide_frame(front, phase, progress, message, width_mm):
    """Keep labels outside the camera pixels so all four margins remain visible."""
    image = np.full((628, 640, 3), (31, 28, 22), np.uint8)
    camera = None
    if front and front[1]:
        camera = cv2.imdecode(np.frombuffer(front[1], np.uint8), cv2.IMREAD_COLOR)

    def label(line, x, y, scale, color=(244, 246, 248), weight=1):
        cv2.putText(image, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, weight, cv2.LINE_AA)

    accent = (122, 221, 133) if phase == "Calibration successful" else (96, 201, 255)
    label(phase, 16, 35, 0.76, accent, 2)
    size = f"{width_mm:g} mm"
    label(size, 620 - cv2.getTextSize(size, cv2.FONT_HERSHEY_SIMPLEX, 0.58, 1)[0][0], 33, 0.58)
    if camera is None:
        label("Waiting for the camera", 120, 300, 0.88)
    else:
        height, width = camera.shape[:2]
        scale = min(640 / width, 480 / height)
        w, h = round(width * scale), round(height * scale)
        x, y = (640 - w) // 2, 54 + (480 - h) // 2
        image[y : y + h, x : x + w] = cv2.resize(camera, (w, h))
    if not message.isascii():
        message = "Check Monitor for details."
    if phase == "Motion countdown":
        label(progress, 18, 600, 1.65, accent, 3)
        label("Leave the workspace now.", 160, 570, 0.78, accent, 2)
        label("Stop Calibration cancels the countdown.", 160, 604, 0.59)
    else:
        hint = "   ".join(x for x in (progress, message) if x)
        for i, line in enumerate(textwrap.wrap(hint, width=59)[:3]):
            label(line, 16, 561 + i * 26, 0.54)
    ok, jpg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return jpg.tobytes() if ok else None
