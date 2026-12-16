"""Calibration for the final Q1 ISP JPEG. No image processing in the driver."""

import math
from datetime import date
from pathlib import Path

import yaml


FRAME_ID = "primebot_q1_head_camera_optical"
DEFAULT_FILE = "/opt/phanthy-motus/models/q1/camera_rgb.yaml"
MIN_TRAIN = 15
HOLDOUT = 5
MAX_RMS_PX = 1.0


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _matrix(field, rows, cols):
    data = field["data"]
    if (field["rows"] != rows or field["cols"] != cols or not isinstance(data, list)
            or len(data) != rows * cols or not all(map(_number, data))):
        raise ValueError("invalid matrix")
    return data


def validate(doc):
    """Only accept a vetted checkerboard fit for this output and optical frame."""
    w, h = doc["image_width"], doc["image_height"]
    if (type(w) is not int or type(h) is not int or min(w, h) <= 0
            or doc["camera_name"] != FRAME_ID or doc["distortion_model"] != "plumb_bob"):
        raise ValueError("wrong camera or model")
    k = _matrix(doc["camera_matrix"], 3, 3)
    k1, k2, p1, p2, k3 = _matrix(doc["distortion_coefficients"], 1, 5)
    if (k[0] <= 0 or k[4] <= 0 or k[1] != 0 or k[3] != 0 or k[6:] != [0, 0, 1]
            or not 0 <= k[2] < w or not 0 <= k[5] < h):
        raise ValueError("invalid camera matrix")
    if k3 != 0:
        raise ValueError("expected a fixed-k3 fit")
    # Stop at the first positive zero of 1 + 3*k1*r² + 5*k2*r⁴.
    # A fold beyond the field of view is irrelevant, including roundoff
    # from fitting a nearly undistorted lens.
    discriminant = 9 * k1 * k1 - 20 * k2
    if discriminant >= 0 and (k1 < 0 or k2 < 0):
        r2 = 2 / (math.sqrt(discriminant) - 3 * k1)
        reach = math.sqrt(r2) * (1 + k1 * r2 + k2 * r2 * r2) - 3 * math.hypot(p1, p2) * r2
        corner = math.hypot(max(k[2], w - k[2]) / k[0], max(k[5], h - k[5]) / k[4])
        if not math.isfinite(reach) or reach <= corner:
            raise ValueError("radial distortion folds inside the image")
    check = doc["checkerboard"]
    date.fromisoformat(check["measured_on"])
    board = check["inner_corners"]
    if (not isinstance(board, list) or len(board) != 2 or any(type(v) is not int or v < 3 for v in board)
            or not _number(check["square_mm"]) or check["square_mm"] <= 0):
        raise ValueError("invalid checkerboard")
    if (type(check["train_views"]) is not int or check["train_views"] < MIN_TRAIN
            or type(check["test_views"]) is not int or check["test_views"] < HOLDOUT):
        raise ValueError("insufficient views")
    for key in ("train_rms_px", "worst_test_rms_px"):
        error = check[key]
        if not _number(error) or not 0 <= error <= MAX_RMS_PX:
            raise ValueError(f"{key} must be within {MAX_RMS_PX} px, got {error}")


def load_calibration(path):
    try:
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        validate(doc)
        return doc, "loaded"
    except FileNotFoundError:
        return None, "missing"
    except (OSError, yaml.YAMLError, KeyError, ValueError, TypeError, ArithmeticError, RecursionError):
        return None, "invalid"


def optics(calibration, dimensions):
    doc, status = calibration
    vendor = {"frame_id": FRAME_ID}
    unknown = {"source": "unknown", "vendor": vendor}
    if doc is None:
        return unknown, status
    if dimensions == (None, None):
        return unknown, "awaiting_frame"
    if dimensions != (doc["image_width"], doc["image_height"]):
        return unknown, "resolution_mismatch"
    check = doc["checkerboard"]
    vendor.update(ros_distortion_model=doc["distortion_model"],
                  calibration_method="checkerboard", worst_test_rms_px=check["worst_test_rms_px"])
    return dict(K=doc["camera_matrix"]["data"], D=doc["distortion_coefficients"]["data"],
                distortion_model="pinhole", source="measured", measured_on=check["measured_on"],
                vendor=vendor), "valid"
