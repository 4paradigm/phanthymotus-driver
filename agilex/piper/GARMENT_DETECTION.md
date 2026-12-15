# Garment detection on PiPER

**Garment detection** (`garment_detection`, processor) is the PiPER port of the
Franka FR3 T-shirt perception card. It turns one live RGB frame into pixel
landmarks, optional optical millimetres and a review-only fold preview.

## Migrated scope

| Franka FR3 module | PiPER module | Status |
| --- | --- | --- |
| `garment_detection.py` | `agilex/piper/garment_detection.py` | Migrated; upright normalisation keeps the collar-up geometry on a tilted camera |
| `garment_plugin.py` | `agilex/piper/garment_plugin.py` | Migrated to the PiPER live color topic and card lifecycle |
| `garment_depth.py` | `agilex/piper/garment_depth.py` | Migrated to native RealSense depth plus factory depth-to-color alignment |
| `garment_frame.py` | `agilex/piper/garment_frame.py` | Migrated; camera-to-base JSON in millimetres |
| `garment_fold.py` | `agilex/piper/garment_fold.py` | Migrated; millimetre waypoints, still review-only |
| 2D fold planning | `agilex/piper/garment_fold2d.py` | Pixel-only fallback when depth is unavailable |
| Site plain checkerboard | `agilex/piper/deploy/garment_chessboard.py`, `agilex/piper/garment_table.py` | Pixel-to-table/base calibration without ChArUco |

Depth uses the RealSense **factory** depth-to-color calibration, because the
PiPER color image comes from the UVC/V4L2 interface while depth comes from the
SDK. The two streams must be the same 640x480, unflipped, uncropped view. This is
a verification step, not an assumption to deploy blind.

## Contract

- Input: `<namespace>/piper/camera/live`, `CompressedImage` JPEG, from
  `piper_camera_live`. The card subscribes itself; it never opens V4L2.
- Optional input: `<namespace>/piper/camera/depth`, `image/depth-zlib`, from
  `piper_camera_depth`. Frames are paired within 250 ms. Missing depth, a stale
  frame or a size mismatch leaves the 2D result intact and adds `depth_error`.
- Output: `<namespace>/piper/garment_detection/result`, `data/json`:
  `status`, `image_size`, `candidates_px`, `references_px`, `collar_px`,
  `rotation_deg`, trimmed `objects`, `review_only: true`, `executable: false`.
  With depth: `camera_points_mm`, `raw_mm`, `stable_mm`, `units: "mm"`,
  `depth_calibrated: true`. With a camera-to-base file: `base_xyz`,
  `calibrated: true`, `base_frame`.
- `fold_plan` is either pixel-only (`garment_fold2d`) or millimetre
  (`garment_fold`). Both carry `executable: false`; nothing is sent to the arm.
- Actions: `start` (optional `input_topic`, `stage`), `info`, `stop`.

## Operation

### 1. Enable color and depth

```bash
# Identify the color and depth nodes on the host; do not guess.
v4l2-ctl --list-devices
v4l2-ctl --list-formats-ext -d /dev/videoX
```

Merge `deploy/camera.compose.yml` and `deploy/depth.compose.yml` into the site
Compose file, set `PIPER_CAMERA_DEVICE`, `PIPER_DEPTH_VIDEO_DEVICE`,
`PIPER_DEPTH_METADATA_DEVICE`, `PIPER_DEPTH_USB_DEVICE`, and keep:

```yaml
camera:
  live:
    enabled: true
    width: 640
    height: 480
```

Start the driver, start **Depth camera**, then read its `info`. It must show
`color_calibrated: true`; otherwise the garment card stays in 2D only.

### 2. Verify the color/depth view

Place a flat object at a measured distance (for example 500 mm from the camera
front) and start **Garment detection**. In `info`, `raw_mm` Z should match the
tape measure within a few millimetres. If it does not, the V4L2 color view is
cropped, flipped or otherwise different from the SDK color profile. Fix the
camera configuration; do not compensate by editing the factory calibration.

### 3. Camera-to-base (touch-point) calibration

Depth alone gives the color optical frame. To get `base_link` coordinates:

1. Verify the PiPER TCP first (`intent_control.tcp_verified`). Base coordinates
   are meaningless if the arm pose does not describe the real gripper tip.
2. Place a flat shirt, start **Garment detection**, and read `stable_mm` for at
   least four non-collinear landmarks (both sleeve tips, both hems, collar).
3. Touch the same physical points with the gripper tip and record each pose in
   `base_link` millimetres.
4. Write the pairs and fit the rigid transform:

```bash
cat > /tmp/garment_pairs.json <<'JSON'
[
  {"camera_mm": [-201.2, -112.8, 502.1], "base_mm": [410.0, -80.0, 35.0]},
  {"camera_mm": [198.4, -110.7, 498.6], "base_mm": [610.0, 120.0, 32.0]},
  {"camera_mm": [-140.0, 210.5, 510.2], "base_mm": [470.0, 10.0, 28.0]},
  {"camera_mm": [120.0, 205.1, 505.0], "base_mm": [580.0, 190.0, 30.0]}
]
JSON
python3 agilex/piper/deploy/garment_camera_calibration.py \
  --pairs /tmp/garment_pairs.json \
  --out /opt/phanthy-motus/models/garment/camera_to_base.json \
  --serial <RealSense serial> --max-rms-mm 5
```

The script refuses fewer than three pairs, collinear points and an RMS residual
above the limit. Set the result in the driver configuration and restart:

```yaml
garment_detection:
  extrinsics: /opt/models/camera_to_base.json
  base_frame: base_link
```

`info` then reports `extrinsics_configured: true`; results add `base_xyz` and
`calibrated: true`. Remove or empty `extrinsics` to go back to optical-only.

### 3b. Plain checkerboard on the table (no ChArUco, no depth)

The site's printed target is an ordinary black/white checkerboard taped flat on
the table. No `cv2.aruco` or contrib package is needed; OpenCV's normal
chessboard detector is enough.

1. Count the **squares** across and down (the board in the site photo is seven
   across and ten down; confirm the printed label). Measure one printed square
   with a ruler; do not assume 25 mm.
2. Capture one top image. `piper_photo capture` or a saved live frame is fine.
3. Detect and preview the corner order:

```bash
PYTHONPATH=. python3 agilex/piper/deploy/garment_chessboard.py \
  --image top.jpg --cols 7 --rows 10 --square-mm 25 \
  --preview top.chessboard.jpg --out board_check.json
```

Open `top.chessboard.jpg`. Corner 0 must be the **top-left** pattern corner and
the rows must follow the image. Keep the board roughly upright; a plain board
has no marker to resolve a 180-degree ambiguity.

4. Verify the PiPER TCP, then touch 3-4 **square centres** (not inner corners)
with the gripper tip and record each `base_mm`. The square index is
`[row, col]`, zero-based from the preview's origin:

```json
[
  {"square": [0, 0], "base_mm": [410.0, -80.0, 35.0]},
  {"square": [0, 6], "base_mm": [610.0, -80.0, 35.0]},
  {"square": [9, 6], "base_mm": [610.0, 120.0, 35.0]},
  {"square": [4, 3], "base_mm": [510.0, 20.0, 35.0]}
]
```

5. Fit the table calibration:

```bash
PYTHONPATH=. python3 agilex/piper/deploy/garment_chessboard.py \
  --image top.jpg --cols 7 --rows 10 --square-mm 25 \
  --touches touches.json \
  --out /opt/phanthy-motus/models/garment/table_calibration.json
```

Check `rmse_mm` (a few millimetres is usable). This maps any detected pixel to
`base_link` on the table plane and does not need depth. Configure:

```yaml
garment_detection:
  table_calibration: /opt/models/table_calibration.json
```

After restart, `info` shows `table_calibration_loaded: true`; results add
`base_xyz`, `calibrated: true` and `calibration_source: table_homography`.
Depth, when available, still wins; the table path is the fallback. For a
dual-arm cell, run the touch fit separately for each arm: the pixel→board
homography is shared, but `T_base_board` is base-specific.

If the depth card is present and you also want `T_base_camera`, add the
RealSense colour intrinsics from `piper_camera_depth info`
(`color_camera_info[0].K`/`D`) and `--camera-out`:

```bash
... --fx 615.2 --fy 614.9 --ppx 321.4 --ppy 238.7 \
    --distortion "...5 values from D..." \
    --camera-out /opt/phanthy-motus/models/garment/camera_to_base.json
```

### 4. Safety

The card only publishes data. Gripper motion, TCP verification and any physical
fold remain separate, supervised work on **Arm control**. Never reuse Franka
joint angles, hand-eye matrices or grasp coordinates on PiPER.

## Configuration

```yaml
garment_detection:
  weights: /opt/models/deepfashion2_yolov8s-seg.pt
  stage: flat
  extrinsics: ""
  table_calibration: ""
  base_frame: base_link
```

An empty `weights` keeps the card unregistered. The model and calibration files
are mounted read-only from `/opt/phanthy-motus/models/garment`. Camera consent
comes from `deploy/camera.compose.yml`; depth also needs `deploy/depth.compose.yml`.

## Known limits

- Detection assumes a flat, fully visible short-sleeved shirt with the collar at
  the top after upright normalisation. Cropped, occluded or partially folded
  garments are rejected with an explicit status instead of guessed landmarks.
- The factory depth-to-color calibration is valid only if V4L2 and the SDK use
  the same view. Verify it on site; no software can silently repair a cropped or
  mirrored color stream.
- Millimetre plans are review-only. TCP, hand-eye and gripper feedback are
  separately verified work.
- The model runs on CPU. Expect well below camera rate on a Jetson.

## Tests

```bash
python -m pytest -q tests/test_piper_garment.py tests/test_piper_garment_calibration.py \
  tests/test_piper_chessboard.py tests/test_piper_camera_depth.py
```
