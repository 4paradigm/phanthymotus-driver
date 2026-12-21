"""Offline garment perception. Input is BGR, coordinates are image pixels."""
import argparse
import json
import os
import sys
from pathlib import Path

# Local offline demo dependencies live outside the driver repository.
DEMO = Path(__file__).resolve().parents[3]
WORK = DEMO / "work"
if __name__ == "__main__" and (WORK / "vision_deps").is_dir():
    sys.path.insert(0, str(WORK / "vision_deps"))
    os.environ.setdefault("YOLO_CONFIG_DIR", str(WORK / "yolo_config"))

import cv2
import numpy as np


def main_outline(contour, width, height):
    """Separate mask islands joined by thin polygon bridges."""
    if len(contour) < 3:
        return []
    mask = np.zeros((height, width), np.uint8)
    cv2.fillPoly(mask, [np.int32(contour)], 1)
    size = max(3, int(min(width, height)*.009) | 1)
    clean = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((size, size), np.uint8))
    parts, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not parts:
        return []
    largest = max(parts, key=cv2.contourArea)
    if cv2.contourArea(largest) < .75 * mask.sum():
        return []
    return largest.reshape(-1, 2).tolist()


def inspect_outline(contour, width, height):
    """Geometric candidates only. Assumes a flat shirt with collar at the top."""
    pts = np.asarray(contour, dtype=np.int32).reshape(-1, 2)
    if len(pts) < 3 or cv2.contourArea(pts) < 100:
        return {"status": "invalid_mask"}
    x, y, w, h = cv2.boundingRect(pts)
    margin = max(3, round(min(width, height) * 0.01))
    edges = [name for name, gap in zip(
        ("left", "top", "right", "bottom"),
        (x, y, width-x-w, height-y-h)) if gap <= margin]
    if edges:
        return {"status": "possibly_cropped", "edges": edges}

    # Sample the filled mask so results do not depend on polygon vertex order.
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [pts - (x, y)], 1)
    left = mask.argmax(axis=1)
    right = w - 1 - mask[:, ::-1].argmax(axis=1)
    torso = slice(int(.55*h), int(.85*h))
    lo, hi = int(np.median(left[torso])), int(np.median(right[torso]))
    bad = {"status": "ambiguous_shape"}
    if min(w, h) < 40 or hi-lo < .3*w:
        return bad
    points, refs = {}, {}
    for side, edge, column, sign in (("left", left, lo, -1), ("right", right, hi, 1)):
        rows = np.arange(int(.04*h), int(.50*h))
        span = sign * (edge[rows] - column)
        if span.max() < .07*w:
            return bad
        # Look for a long, mostly vertical outer seam on either side.
        poly = cv2.approxPolyDP(pts, .018*h, True).reshape(-1, 2) - (x, y)
        seams = []
        for u, v in zip(poly, np.roll(poly, -1, axis=0)):
            dx, dy = abs(v-u)
            if (.09*h <= dy <= .36*h and dx <= .85*dy
                    and max(u[1], v[1]) < .52*h
                    and min(sign*(u[0]-column), sign*(v[0]-column)) > .025*w):
                seams.append((int(dy), int((u[1]+v[1])//2)))
        if not seams:
            return bad
        mid = max(seams)[1]
        # Shoulder proxy: intersection of torso side projection and upper outline.
        shoulder = int(mask[:, column].argmax())
        if shoulder > .24*h or shoulder >= mid:
            return bad
        band = np.arange(int(.95*h), h)
        row = int(band[np.argmax(sign*edge[band] + .6*band)])
        if abs(edge[row]-column) > .15*w:
            return bad
        points[side+"_sleeve_tip"] = [int(x+edge[mid]), y+mid]
        points[side+"_hem"] = [int(x+edge[row]), y+row]
        corners = [u for u in poly if u[1] < min(mid, .15*h)
                   and abs(u[0]-column) < .08*w]
        if corners:
            column = int(min(corners, key=lambda u: abs(u[0]-column))[0])
            shoulder = int(mask[:, column].argmax())
        refs[side+"_shoulder"] = [x+column, y+shoulder]
    return {"status": "review_candidates", "candidates_px": points,
            "references_px": refs}


def extra_landmarks(outline, refs):
    """Estimate underarms from concavity and neck opening from its upper notch."""
    pts = np.int32(outline).reshape(-1, 2)
    x, y, w, h = cv2.boundingRect(pts)
    poly = cv2.approxPolyDP(pts, .008*h, True)
    try:
        defects = cv2.convexityDefects(poly, cv2.convexHull(poly, returnPoints=False))
    except cv2.error:
        return {}, None
    center = (refs["left_shoulder"][0] + refs["right_shoulder"][0]) / 2
    extra = {}
    for side, sign in (("left", -1), ("right", 1)):
        choices = []
        for _, _, idx, depth in ([] if defects is None else defects):
            u, v = map(int, poly[idx, 0])
            if (.2*h < v-y < .52*h and .14*w < sign*(u-center) < .42*w
                    and depth/256 > .045*w):
                choices.append((int(depth), [u, v]))
        if choices:
            extra[side+"_armpit"] = max(choices)[1]

    # Estimate opening center halfway between the back edge and the inner seam.
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [pts-(x, y)], 1)
    top = mask.argmax(axis=0)
    mid = int(center-x)
    radius = int(.13*w)
    band = top[mid-radius:mid+radius+1]
    if len(band) != 2*radius+1 or radius < 4:
        return extra, None
    peak = int(np.argmax(band))
    if not .45*radius < peak < 1.55*radius:
        return extra, None
    l = int(band[:peak].argmin())
    r = peak + int(band[peak:].argmin())
    if band[peak]-max(band[l], band[r]) < .018*h or r-l < .09*w:
        return extra, None
    return extra, [x+mid-radius+(l+r)//2, y+int(band[peak])]


def collar_center(frame, notch, width):
    """Require a curved dark seam below the back edge. Otherwise abstain."""
    if notch is None:
        return None
    x, y = notch
    span = int(.055*width)
    roi = frame[y:y+int(.11*width), x-span:x+span+1]
    if span < 5 or roi.size == 0:
        return None
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.float32)
    smooth = cv2.GaussianBlur(gray, (3, 3), 0)
    dark = cv2.GaussianBlur(gray, (0, 0), max(2, width*.003)) - smooth
    scores = []
    for curve in (.009, .015, .022):
        offset = np.rint(curve*width*(np.arange(-span, span+1)/span)**2).astype(int)
        for row in range(int(.035*width), len(gray)):
            values = dark[row-offset, np.arange(len(offset))]
            scores.append((float(np.median(values)), row))
    if not scores or max(scores)[0] < 7:
        return None
    return [x, y + max(scores)[1]//2]


def draw_points(frame, data):
    scale = max(.5, frame.shape[1]/2250)
    for group, color in (("references_px", (255, 180, 30)), ("candidates_px", (0, 150, 255)),
                         ("neck", (220, 60, 235))):
        points = data.get(group, {})
        if group == "neck" and data.get("collar_px"):
            points = {"collar": data["collar_px"]}
        for name, pt in points.items():
            cv2.circle(frame, tuple(pt), int(13*scale), color, -1)
            label = name.replace("_tip", "")
            tw = cv2.getTextSize(label, 0, scale, 2)[0][0]
            tx = min(max(2, pt[0]-tw//2), frame.shape[1]-tw-3)
            ty = pt[1]+int(52*scale) if pt[1] < 85*scale else pt[1]-int(24*scale)
            for ink, thickness in [((20,20,20), 5), (color, 2)]:
                cv2.putText(frame, label, (tx, ty), 0, scale, ink, thickness, cv2.LINE_AA)


class GarmentDetector:
    def __init__(self, weights):
        from ultralytics import YOLO
        self.model = YOLO(str(weights), task="segment")

    def detect(self, frame):
        h, w = frame.shape[:2]
        result = self.model.predict(frame, imgsz=640, conf=.1, device="cpu", verbose=False)[0]
        data = {"image_size": [w, h], "status": "no_detection",
                "candidates_px": {}, "references_px": {}, "collar_px": None, "objects": []}
        for i, box in enumerate(result.boxes):
            contour = [] if result.masks is None else result.masks.xy[i].round().astype(int).tolist()
            data["objects"].append({
                "category": result.names[int(box.cls.item())],
                "confidence": round(float(box.conf.item()), 4),
                "bbox_xyxy": box.xyxy[0].round().int().tolist(), "contour_px": contour})
        selected = [obj for obj in data["objects"] if obj["confidence"] >= .6]
        if len(selected) > 1:
            data["status"] = "multiple_detections"
        elif selected and selected[0]["category"] == "short_sleeved_shirt":
            outline = main_outline(selected[0]["contour_px"], w, h)
            data["outline_px"] = outline
            data.update(inspect_outline(outline, w, h))
            if data["status"] == "review_candidates":
                extra, notch = extra_landmarks(outline, data["references_px"])
                data["references_px"].update(extra)
                data["collar_px"] = collar_center(frame, notch, cv2.boundingRect(np.int32(outline))[2])
        elif data["objects"]:
            data["status"] = "uncertain_or_other"
        return data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("images", nargs="+", type=Path)
    if len(sys.argv) == 1 and (WORK / "deepfashion2_yolov8s-seg.pt").is_file():
        # VS Code Run Python File supplies no command-line arguments.
        args = parser.parse_args([
            "--weights", str(WORK / "deepfashion2_yolov8s-seg.pt"),
            "--out", str(DEMO / "outputs" / "garment_v3"),
            *(str(path) for path in sorted(WORK.glob("shirt_demo_*.jpg"))),
            str(WORK / "ep41_start.png"), str(WORK / "1777454526.160053.png"),
            str(WORK / "1777454536.622897.png"),
        ])
    else:
        args = parser.parse_args()
    print("Output:", args.out)
    args.out.mkdir(parents=True, exist_ok=True)
    detector = GarmentDetector(args.weights)
    for path in args.images:
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"Cannot read {path}")
        data = detector.detect(frame)
        data["image"] = path.name
        if data.get("outline_px"):
            cv2.polylines(frame, [np.int32(data["outline_px"])], True, (0, 230, 130), 3)
        draw_points(frame, data)
        cv2.putText(frame, data["status"], (12, 32), 0, .75, (0, 220, 255), 2)
        (args.out / (path.name + ".json")).write_text(json.dumps(data, indent=2), encoding="utf8")
        if not cv2.imwrite(str(args.out / (path.name + ".preview.jpg")), frame):
            raise IOError("Cannot save preview")
        print(path.name, data["status"], data.get("edges"), [(o["category"], o["confidence"]) for o in data["objects"]])


if __name__ == "__main__":
    main()
