"""Real OpenCV checks for preview motion, depth-assisted tracking and resets."""
import importlib.util
import math
from pathlib import Path

import cv2
import numpy as np
import pytest


BUMI = Path(__file__).resolve().parents[1] / "noetix" / "bumi"
spec = importlib.util.spec_from_file_location("noetix.bumi.camera_stabilization", BUMI / "camera_stabilization.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
CameraStabilizer = module.CameraStabilizer
GyroBuffer = module.GyroBuffer


def scene():
    texture = np.random.default_rng(12).integers(60, 190, (240, 320), dtype=np.uint8)
    image = cv2.cvtColor(cv2.GaussianBlur(texture, (3, 3), 0), cv2.COLOR_GRAY2BGR)
    cv2.circle(image, (100, 120), 6, (0, 0, 255), -1)
    cv2.circle(image, (220, 120), 6, (0, 255, 0), -1)
    return image


def marker_pose(image):
    blue, green, red = cv2.split(image)
    ry, rx = np.where((red > 220) & (green < 30) & (blue < 30))
    gy, gx = np.where((green > 220) & (red < 30) & (blue < 30))
    return [(rx.mean() + gx.mean()) / 2, (ry.mean() + gy.mean()) / 2,
            math.atan2(gy.mean() - ry.mean(), gx.mean() - rx.mean())]


def test_reduces_translation_and_roll_jitter_with_actual_optical_flow():
    base = scene()
    stabilizer = CameraStabilizer()
    raw, stable = [], []
    for index in range(100):
        t = index / 30
        matrix = cv2.getRotationMatrix2D((159.5, 119.5), 2 * math.sin(2 * math.pi * 5 * t), 1)
        matrix[:, 2] += [7 * math.sin(2 * math.pi * 7 * t), 5 * math.sin(2 * math.pi * 6 * t)]
        frame = cv2.warpAffine(base, matrix, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, t)
        raw.append(marker_pose(frame))
        stable.append(marker_pose(output))
    raw_jitter = np.std(np.diff(np.array(raw)[10:], axis=0), axis=0)
    stable_jitter = np.std(np.diff(np.array(stable)[10:], axis=0), axis=0)
    assert np.all(stable_jitter < raw_jitter * 0.6), (raw_jitter, stable_jitter)


def test_retains_intentional_pan_instead_of_freezing_the_view():
    base, stabilizer = scene(), CameraStabilizer()
    positions = []
    for index in range(120):
        matrix = np.float32([[1, 0, index * 0.5], [0, 1, 0]])
        frame = cv2.warpAffine(base, matrix, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, index / 30)
        positions.append(marker_pose(output)[0])
    assert positions[-1] - positions[0] > 0.85 * 59.5 * CameraStabilizer._ZOOM
    assert (positions[-1] - positions[-31]) / 30 == pytest.approx(0.5 * CameraStabilizer._ZOOM, abs=0.05)


@pytest.mark.parametrize('fps, use_gyro', [(15, False), (30, True)])
def test_turn_preserves_pan_speed_and_smooths_footfalls(fps, use_gyro):
    # Project a textured cylinder into a Brown lens. Measure the rendered scene,
    # including perspective and crop, independently of the estimated transforms.
    intr = brown_intrinsics()
    st = CameraStabilizer(intr)
    texture = np.random.default_rng(3621).integers(50, 200, (440, 1000), dtype=np.uint8)
    panorama = cv2.cvtColor(cv2.GaussianBlur(texture, (3, 3), 0), cv2.COLOR_GRAY2BGR)
    depth = np.full((240, 320), 3000, np.uint16)
    y, x = np.indices(depth.shape, dtype=np.float32)
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    rays = cv2.undistortPoints(np.stack((x, y), axis=-1).reshape(-1, 1, 2),
                               k, np.array(intr['coeffs']))
    u, v = rays.reshape(240, 320, 2).transpose(2, 0, 1)
    azimuth = np.arctan(u)
    rows = 220 + 300*v/np.hypot(u, 1.)
    speed, amplitude, frequency = math.radians(20), 4/300, 4*math.pi
    steps, limited, used = [], [], []
    next_sample = 0.
    for i in range(3*fps+1):
        t = i/fps
        yaw = speed*t + amplitude*math.sin(frequency*t)
        frame = cv2.remap(panorama, 675 + 300*(azimuth-yaw), rows, cv2.INTER_CUBIC)
        if use_gyro:
            samples = []
            while next_sample <= t+1e-9:
                rate = speed + amplitude*frequency*math.cos(frequency*next_sample)
                samples.append(dict(stamp_ns=round((100.+next_sample)*1e9), angular_vel=[0, -rate, 0]))
                next_sample += .005
            st.add_camera_imu(samples)
        else:
            st.reset_imu()  # Missing IMU timestamps must preserve visual tracking.
        result = st.process(frame, depth, t, capture_stamp=100.+t)
        view = result[60:180, 80:240, 0].astype(np.float32)
        if i > fps:
            steps.append(cv2.phaseCorrelate(previous, view)[0][0])
            limited.append(st.status['crop_limited'])
            used.append(st.status['imu_frame'] == 'used')
        previous = view
    expected = speed*300*st._ZOOM/fps
    assert np.mean(steps) == pytest.approx(expected, rel=.06)
    assert np.std(steps) < .18*expected
    assert sum(limited) <= .1*len(steps)
    if use_gyro:
        assert sum(used) >= .9*len(steps)


def test_pan_history_does_not_drive_a_stop_reversal_or_reacquisition(monkeypatch):
    st, frame = CameraStabilizer(brown_intrinsics()), scene()
    motion = np.array([5., 0., 0.])
    monkeypatch.setattr(st, '_motion', lambda *args: motion)
    for i in range(15):
        st.process(frame, None, i/30)
    assert st.status['pan_follow']
    motion[0] = 0.
    st.process(frame, None, 15/30)
    assert not st.status['pan_follow']
    motion[0] = -5.
    st.process(frame, None, 16/30)
    assert not st.status['pan_follow']
    for i in range(17, 32):
        st.process(frame, None, i/30)
    assert st.status['pan_follow']
    motion = None
    st.process(frame, None, 32/30)
    assert st.status['motion_model'] == 'none'
    motion = np.array([-5., 0., 0.])
    st.process(frame, None, 33/30)
    assert not st.status['pan_follow']


def test_sway_and_cancelled_rotation_do_not_start_a_pan():
    st = CameraStabilizer(intrinsics())
    st.process(scene(), None, 0.)
    previous = 0.
    for i in range(1, 91):
        # A real yaw rate largely cancelled by sideways translation. The
        # remaining image motion is oscillatory despite a continuous turn.
        sway = 9.*math.sin(2*math.pi*.8*i/30)
        st._accepted_gyro = cv2.Rodrigues(np.array([0., .01, 0.]))[0]
        motion = np.array([sway-previous-300*math.tan(.01), 0., 0.])
        previous = sway
        _, st._correction, st._rotation = st._filter(motion, 1/30)
        assert not st._pan_follow


def test_pan_stop_does_not_coast_past_the_camera_position():
    stabilizer, base, positions = CameraStabilizer(), scene(), []
    for index in range(150):
        frame = np.roll(base, min(index * 2, 40), axis=1)
        output = stabilizer.process(frame, None, index / 30)
        positions.append(marker_pose(output)[0])
    # The running preview keeps its crop; a fresh stabilizer is uncropped.
    zoom = stabilizer.status['zoom']
    expected = 159.5 + (marker_pose(frame)[0] - 159.5) * zoom
    assert max(positions) < expected + 2
    assert abs(positions[-1] - expected) < 2


def test_slow_sideways_sway_is_not_amplified_by_the_filter(monkeypatch):
    stabilizer, base, raw, stable = CameraStabilizer(), scene(), [], []
    motion = np.zeros(3)
    # Perfect motion estimates isolate the filter from optical-flow errors.
    monkeypatch.setattr(stabilizer, "_motion", lambda *args: motion.copy())
    last_shift = 0
    fps, frequency = 20, 0.15
    for index in range(round(3 * fps / frequency)):
        shift = 20 * math.sin(2 * math.pi * frequency * index / fps)
        motion[0], last_shift = shift - last_shift, shift
        frame = cv2.warpAffine(base, np.float32([[1, 0, shift], [0, 1, 0]]),
                               (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, index / fps)
        raw.append(marker_pose(frame)[0])
        stable.append(marker_pose(output)[0] / CameraStabilizer._ZOOM)
    start = round(fps / frequency)
    assert np.std(stable[start:]) <= 1.01 * np.std(raw[start:])


@pytest.mark.parametrize('active_crop', [False, True])
def test_resampling_preserves_fine_detail_contrast(active_crop):
    h, w, frequency = 480, 640, 0.25
    row = np.rint(128 + 60 * np.cos(2 * math.pi * frequency * np.arange(w))).astype(np.uint8)
    frame = np.repeat(np.tile(row, (h, 1))[:, :, None], 3, axis=2)
    stabilizer = CameraStabilizer()
    if active_crop:
        textured = cv2.resize(scene(), (w, h))
        stabilizer.process(textured, None, 0)
        stabilizer.process(np.roll(textured, 5, axis=1), None, 1/30)
    output = stabilizer.process(frame, None, 2/30 if active_crop else 0)
    zoom = stabilizer.status['zoom']
    assert (zoom > 1) is active_crop
    x = np.arange(40, w - 40)
    source_x = (x - (w - 1) / 2) / zoom + (w - 1) / 2
    basis = np.column_stack((np.cos(2 * math.pi * frequency * source_x),
                             np.sin(2 * math.pi * frequency * source_x), np.ones(len(x))))
    fitted = np.linalg.lstsq(basis, output[h // 2, x, 0], rcond=None)[0]
    assert np.linalg.norm(fitted[:2]) >= 60 * 0.9


@pytest.mark.parametrize("shape", [(480, 640), (360, 640)])
@pytest.mark.parametrize("angle", [-3, 0, 3])
def test_combined_rotation_and_translation_never_sample_outside_the_frame(shape, angle):
    h, w = shape
    stabilizer = CameraStabilizer()
    stabilizer._shape = shape
    stabilizer._prepare_camera(shape)
    matrix, _, _ = stabilizer._bounded_transform(
        cv2.Rodrigues(np.array([0., 0., math.radians(angle)]))[0], np.array([200., -200.]))
    inverse = np.linalg.inv(matrix)
    corners = np.array([[0, 0, 1], [w - 1, 0, 1], [0, h - 1, 1], [w - 1, h - 1, 1]])
    source = corners @ inverse.T
    source = source[:, :2] / source[:, 2:]
    assert np.all(source >= 0)
    assert np.all(source <= [w - 1, h - 1])


def test_preview_does_not_modify_raw_rgb_or_depth():
    depth = np.full((240, 320), 1000, dtype=np.uint16)
    depth[60:160, 100:200] = 2000
    depth[80:100, 120:140] = 0
    color = cv2.cvtColor((depth / 10).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    original_color, original_depth = color.copy(), depth.copy()
    output = CameraStabilizer().process(color, depth, 0)
    assert output.shape == color.shape and output.dtype == color.dtype
    assert output is color  # A first frame has no observed motion to correct.
    np.testing.assert_array_equal(color, original_color)
    np.testing.assert_array_equal(depth, original_depth)


@pytest.mark.parametrize("stamp", [0.0, 0.01, 1.0, float("nan")])
def test_timing_discontinuities_reset_to_a_fresh_trajectory(stamp):
    base, stabilizer = scene(), CameraStabilizer()
    stabilizer.process(base, None, 0)
    shifted = np.roll(base, 4, axis=1)
    stabilizer.process(shifted, None, 1 / 30)
    output = stabilizer.process(base, None, stamp)
    expected = CameraStabilizer().process(base, None, stamp)
    np.testing.assert_array_equal(output, expected)


def test_resolution_change_and_missing_features_reset_without_stopping_capture():
    stabilizer = CameraStabilizer()
    stabilizer.process(scene(), None, 0)
    for index, image in enumerate((np.full((480, 640, 3), 100, np.uint8),
                                   np.full((480, 640, 3), 100, np.uint8), scene()), 1):
        output = stabilizer.process(image, None, index / 30)
        expected = CameraStabilizer().process(image, None, index / 30)
        np.testing.assert_array_equal(output, expected)


@pytest.mark.parametrize("fps", [15, 20, 30])
def test_walking_translation_is_smoothed_at_different_capture_rates(fps):
    # Production captures 640x480: its six-percent crop accommodates this walk.
    # At 320x240 the same 22px vertical displacement exceeds the 12.4px usable
    # margin; that distinct limitation is covered by the stress test below.
    stabilizer, base = CameraStabilizer(), cv2.resize(scene(), (640, 480))
    raw, stable, limited, zooms = [], [], [], []
    for index in range(5 * fps):
        t = index / fps
        matrix = np.float32([[1, 0, 18 * math.sin(2 * math.pi * 1.6 * t)],
                             [0, 1, 22 * math.sin(2 * math.pi * 1.8 * t)]])
        frame = cv2.warpAffine(base, matrix, (640, 480), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, t)
        raw.append(marker_pose(frame)[:2])
        stable.append(marker_pose(output)[:2])
        limited.append(stabilizer.status['crop_limited'])
        zooms.append(stabilizer.status['zoom'])
    raw_jitter = np.std(np.diff(np.array(raw)[fps:], axis=0), axis=0)
    stable_jitter = np.std(np.diff(np.array(stable)[fps:], axis=0), axis=0)
    assert np.all(stable_jitter < raw_jitter * 0.45), (raw_jitter, stable_jitter)
    assert not any(limited[fps:])
    assert max(zooms) <= CameraStabilizer._ZOOM


@pytest.mark.parametrize('fps', [15, 20, 30])
def test_over_budget_small_frame_walk_retains_residual_without_zoom_or_border(fps):
    stabilizer, base = CameraStabilizer(), scene()
    raw, stable, limited, zooms = [], [], [], []
    for index in range(5*fps):
        t = index/fps
        matrix = np.float32([[1, 0, 18*math.sin(2*math.pi*1.6*t)],
                             [0, 1, 22*math.sin(2*math.pi*1.8*t)]])
        frame = cv2.warpAffine(base, matrix, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, t)
        raw.append(marker_pose(frame)[:2])
        stable.append(marker_pose(output)[:2])
        limited.append(stabilizer.status['crop_limited'])
        zooms.append(stabilizer.status['zoom'])
        assert output.shape == frame.shape and output.dtype == frame.dtype
        # The colored fiducials legitimately contain zero-valued channels;
        # only the positive-textured perimeter can identify black warp borders.
        assert min(output[:2].min(), output[-2:].min(),
                   output[:, :2].min(), output[:, -2:].min()) > 0
    raw_jitter = np.std(np.diff(np.array(raw)[fps:], axis=0), axis=0)
    stable_jitter = np.std(np.diff(np.array(stable)[fps:], axis=0), axis=0)
    assert any(limited[fps:])
    assert max(zooms) <= CameraStabilizer._ZOOM
    # Preserve honest residual motion at a finite crop boundary, without
    # amplifying the original shake or hiding it by expanding the crop.
    assert np.all(stable_jitter < raw_jitter), (raw_jitter, stable_jitter)
    assert stable_jitter[1] > raw_jitter[1]*.1


def test_within_budget_walking_at_capture_resolution_is_smoothed():
    stabilizer = CameraStabilizer()
    base = cv2.resize(scene(), (640, 480))
    raw, stable, limited = [], [], []
    for index in range(150):
        t = index / 30
        matrix = cv2.getRotationMatrix2D((319.5, 239.5), math.sin(2*math.pi*1.8*t + .4), 1)
        matrix[:, 2] += [6*math.sin(2*math.pi*1.8*t + .8), 18*math.sin(2*math.pi*1.8*t)]
        frame = cv2.warpAffine(base, matrix, (640, 480), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, None, t)
        raw.append(marker_pose(frame))
        stable.append(marker_pose(output))
        limited.append(stabilizer.status['crop_limited'])
    raw_jitter = np.std(np.diff(np.array(raw)[30:], axis=0), axis=0)
    stable_jitter = np.std(np.diff(np.array(stable)[30:], axis=0), axis=0)
    assert np.all(stable_jitter < raw_jitter * .4), (raw_jitter, stable_jitter)
    assert not any(limited[30:])


def test_crop_is_fixed_after_motion_starts_and_resets_to_exact_passthrough():
    stabilizer, base = CameraStabilizer(), scene()
    zooms = []
    for index in range(120):
        shift = round(6*math.sin(2*math.pi*1.8*index/30)) if index < 60 else 0
        frame = np.roll(base, shift, axis=1)
        output = stabilizer.process(frame, None, index/30)
        if index == 0:
            assert output is frame
        zooms.append(stabilizer.status['zoom'])
    cropped = np.array(zooms)[np.array(zooms) > 1]
    assert len(cropped) >= 115
    np.testing.assert_array_equal(cropped, np.full(len(cropped), cropped[0]))
    assert stabilizer.process(base, None, 10) is base
    assert stabilizer.status['zoom'] == 1


def test_static_camera_returns_the_original_object_and_pixels():
    stabilizer, base = CameraStabilizer(), scene()
    original = base.copy()
    for index in range(30):
        assert stabilizer.process(base, None, index/30) is base
        assert stabilizer.status['zoom'] == 1
    np.testing.assert_array_equal(base, original)


def test_short_motion_estimation_failure_does_not_snap_the_view(monkeypatch):
    stabilizer, base = CameraStabilizer(), scene()
    for index in range(15):
        frame = np.roll(base, index, axis=1)
        previous = stabilizer.process(frame, None, index / 30)
    monkeypatch.setattr(stabilizer, "_motion", lambda *args: None)
    monkeypatch.setattr(stabilizer, "_translation", lambda *args: None)
    current = stabilizer.process(frame, None, 15 / 30)
    assert np.linalg.norm(np.array(marker_pose(current)[:2]) - marker_pose(previous)[:2]) < 2


def test_phase_correlation_recovers_translation_when_lk_fails(monkeypatch):
    stabilizer, base = CameraStabilizer(), scene()
    previous = stabilizer.process(base, None, 0)
    monkeypatch.setattr(stabilizer, "_motion", lambda *args: None)
    frame = np.roll(np.roll(base, 7, axis=1), -5, axis=0)
    current = stabilizer.process(frame, None, 1 / 30)
    assert np.linalg.norm(np.array(marker_pose(current)[:2]) - marker_pose(previous)[:2]) < 1.5


def test_untextured_background_does_not_follow_a_moving_foreground(monkeypatch):
    stabilizer = CameraStabilizer()
    rng = np.random.default_rng(4)
    person = rng.integers(0, 255, (120, 120, 3), dtype=np.uint8)
    previous = np.full((240, 320, 3), 100, np.uint8)
    previous[60:180, 100:220] = person
    current = np.full_like(previous, 100)
    current[60:180, 110:230] = person
    first = stabilizer.process(previous, None, 0)
    monkeypatch.setattr(stabilizer, "_motion", lambda *args: None)
    output = stabilizer.process(current, None, 1 / 30)
    expected = CameraStabilizer().process(current, None, 0)
    np.testing.assert_array_equal(output, expected)


def test_grid_features_follow_background_despite_high_contrast_foreground():
    stabilizer = CameraStabilizer()
    rng = np.random.default_rng(42)
    background = rng.integers(90, 115, (240, 320), dtype=np.uint8)
    background = cv2.GaussianBlur(background, (5, 5), 0)
    person = rng.integers(0, 255, (100, 100), dtype=np.uint8)
    previous = background.copy()
    previous[70:170, 110:210] = person
    current = np.roll(np.roll(background, 4, axis=1), 2, axis=0)
    current[70:170, 125:225] = person
    stabilizer.process(cv2.cvtColor(previous, cv2.COLOR_GRAY2BGR), None, 0)
    gray = stabilizer._clahe.apply(current)
    motion = stabilizer._motion(gray, 1)
    assert motion is not None
    np.testing.assert_allclose(motion[:2], [4, 2], atol=0.6)


def test_no_black_border_during_large_walk_and_camera_motion():
    base = np.full((240, 320, 3), 100, np.uint8)
    for x in range(15, 320, 30):
        for y in range(15, 240, 30):
            cv2.circle(base, (x, y), 3, (200, 200, 200), -1)
    stabilizer = CameraStabilizer()
    for index in range(60):
        matrix = cv2.getRotationMatrix2D((159.5, 119.5), 4 * math.sin(index / 4), 1)
        matrix[:, 2] += [30 * math.sin(index / 3), 35 * math.cos(index / 3)]
        frame = cv2.warpAffine(base, matrix, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        depth = np.full((240, 320), 1000, np.uint16)
        output = stabilizer.process(frame, depth, index / 30)
        assert output.min() > 0
        assert np.all(depth == 1000)


def intrinsics():
    return dict(width=320, height=240, fx=300., fy=301., ppx=159.5, ppy=119.5, coeffs=[0.]*5)


def test_gyro_integration_uses_time_offset_and_optical_axes():
    gyro = GyroBuffer(imu_time_offset_s=0.02)
    for t in np.arange(1., 1.201, 0.025):
        assert gyro.add(t, [0., 0., 0.4])
    # Nominal body Z is optical -Y; scene rays have the opposite rotation.
    expected = cv2.Rodrigues(np.array([0., 0.04, 0.]))[0]
    np.testing.assert_allclose(gyro.rotation(1.02, 1.12), expected, atol=1e-8)


def test_gyro_rejects_bad_samples_stale_intervals_and_long_gaps():
    gyro = GyroBuffer(camera_to_body=[0, 0, 0, 1])
    assert not gyro.add(1, [float('nan'), 0, 0])
    assert not gyro.add(1, [1, 2])
    assert gyro.add(1, [0, 0, 0])
    assert not gyro.add(1, [0, 0, 1])
    assert not gyro.add(0.9, [0, 0, 1])
    assert gyro.rotation(1., 1.2) is None
    assert gyro.add(1.3, [0, 0, 1])
    assert gyro.rotation(1.01, 1.31) is None
    assert gyro.rotation(1.3, 1.32) is not None


@pytest.mark.parametrize("kwargs", [dict(camera_to_body=[0, 0, 0, 0]),
                                    dict(camera_to_body=[0, 0, float('nan'), 1]),
                                    dict(imu_time_offset_s=float('nan')),
                                    dict(imu_time_offset_s=2)])
def test_gyro_configuration_validation(kwargs):
    with pytest.raises(ValueError):
        GyroBuffer(**kwargs)


@pytest.mark.parametrize('calibrated', [False, True])
@pytest.mark.parametrize('affine_failure', [False, True])
def test_wrong_gyro_axes_cannot_move_a_visually_stationary_camera(calibrated, affine_failure, monkeypatch):
    stabilizer = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=calibrated)
    if affine_failure:
        monkeypatch.setattr(cv2, 'estimateAffinePartial2D', lambda *args, **kwargs: (None, None))
    base = scene()
    for t in (100., 100.025, 100.05):
        stabilizer.gyro.add(t, [0, 0.5, 0])
    first = stabilizer.process(base, None, 0, capture_stamp=100.)
    output = stabilizer.process(base, None, 1/30, capture_stamp=100.+1/30)
    assert '_imu' not in stabilizer.status['mode']
    np.testing.assert_array_equal(output, first)


def test_small_wrong_yaw_cannot_drift_a_stationary_view_after_crop_activates():
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    reference = CameraStabilizer(intrinsics())
    base, dt = scene(), 1/30
    frame = np.roll(base, 5, axis=1)
    for index in range(150):
        stamp = index*dt
        # This small inconsistent yaw used to pass the broad residual gate and
        # slowly introduce perspective distortion into a visually static view.
        st.gyro.add(100.+stamp, [0, .05, 0])
        image = base if index == 0 else frame
        output = st.process(image, None, stamp, capture_stamp=100.+stamp)
        expected = reference.process(image, None, stamp, capture_stamp=100.+stamp)
        if index >= 2:
            assert not st.status['mode'].endswith('_imu')
        if index >= 90:
            np.testing.assert_allclose(marker_pose(output), marker_pose(expected), atol=.2)
            assert np.abs(output.astype(float)-expected.astype(float)).mean() < .5
    assert st.status['zoom'] > 1


def test_depth_selects_background_instead_of_near_moving_foreground():
    stabilizer = CameraStabilizer()
    rng = np.random.default_rng(42)
    background = cv2.GaussianBlur(rng.integers(90, 115, (240, 320), dtype=np.uint8), (5, 5), 0)
    person = rng.integers(0, 255, (100, 100), dtype=np.uint8)
    previous = background.copy()
    previous[70:170, 110:210] = person
    current = np.roll(np.roll(background, 4, axis=1), 2, axis=0)
    current[70:170, 125:225] = person
    depth = np.full((240, 320), 3000, np.uint16)
    depth[70:170, 110:210] = 500
    stabilizer.process(cv2.cvtColor(previous, cv2.COLOR_GRAY2BGR), depth, 0)
    motion = stabilizer._motion(stabilizer._clahe.apply(current), 1.)
    assert stabilizer._depth_used
    np.testing.assert_allclose(motion[:2], [4, 2], atol=0.6)


def test_depth_keeps_featureless_background_stationary_when_a_large_person_moves():
    stabilizer = CameraStabilizer()
    person = np.random.default_rng(44).integers(0, 255, (160, 160, 3), dtype=np.uint8)
    previous = np.full((240, 320, 3), 100, np.uint8)
    previous[40:200, 80:240] = person
    current = np.full_like(previous, 100)
    current[40:200, 90:250] = person
    previous_depth = np.full((240, 320), 3000, np.uint16)
    previous_depth[40:200, 80:240] = 500
    current_depth = np.full_like(previous_depth, 3000)
    current_depth[40:200, 90:250] = 500
    assert stabilizer.process(previous, previous_depth, 0) is previous
    output = stabilizer.process(current, current_depth, 1/30)
    # Do not reacquire the foreground or let global phase correlation override
    # the trusted depth observation that the background offers no motion evidence.
    assert output is current
    np.testing.assert_array_equal(output, current)
    assert stabilizer.status['zoom'] == 1
    assert stabilizer.status['motion_model'] == 'none'


def imperfect_depth(depth, *, noise=False, holes=False):
    result = depth.copy()
    if noise:
        # A single plane remains a single plane despite tiny depth fluctuations.
        jitter = np.random.default_rng(121).integers(-5, 6, result.shape)
        result = np.where(result > 0, result.astype(np.int32) + jitter, 0).astype(np.uint16)
    if holes:
        # Only 0.25% invalid pixels; their spacing is smaller than the LK mask.
        result[10::20, 10::20] = 0
    return result


@pytest.mark.parametrize('defect', ['noise', 'holes'])
def test_imperfect_depth_plane_still_stabilizes_real_camera_motion(defect):
    base, stabilizer = scene(), CameraStabilizer()
    depth = imperfect_depth(np.full((240, 320), 3000, np.uint16),
                            noise=defect == 'noise', holes=defect == 'holes')
    raw, stable, models, zooms = [], [], [], []
    for index in range(60):
        shift = 8 * math.sin(2 * math.pi * 1.8 * index / 30)
        frame = cv2.warpAffine(base, np.float32([[1, 0, 0], [0, 1, shift]]),
                               (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = stabilizer.process(frame, depth, index / 30)
        raw.append(marker_pose(frame)[1])
        stable.append(marker_pose(output)[1])
        models.append(stabilizer.status['motion_model'])
        zooms.append(stabilizer.status['zoom'])
    raw_jitter = np.std(np.diff(raw[15:]))
    stable_jitter = np.std(np.diff(stable[15:]))
    assert models[15:].count('background_flow') >= 40, models
    assert all(zoom > 1 for zoom in zooms[15:])
    assert stable_jitter < raw_jitter * .45, (raw_jitter, stable_jitter)


def test_imperfect_depth_still_excludes_a_near_moving_person():
    stabilizer = CameraStabilizer()
    rng = np.random.default_rng(42)
    background = cv2.GaussianBlur(rng.integers(90, 115, (240, 320), dtype=np.uint8), (5, 5), 0)
    person = rng.integers(0, 255, (100, 100), dtype=np.uint8)
    previous = background.copy()
    previous[70:170, 110:210] = person
    current = np.roll(np.roll(background, 4, axis=1), 2, axis=0)
    current[70:170, 125:225] = person
    depth = np.full((240, 320), 3000, np.uint16)
    depth[70:170, 110:210] = 500
    depth = imperfect_depth(depth, noise=True, holes=True)
    stabilizer.process(cv2.cvtColor(previous, cv2.COLOR_GRAY2BGR), depth, 0)
    motion = stabilizer._motion(stabilizer._clahe.apply(current), 1.)
    assert motion is not None
    assert stabilizer._depth_used
    np.testing.assert_allclose(motion[:2], [4, 2], atol=.6)


@pytest.mark.parametrize('person_depth', [500, 2900])
def test_imperfect_depth_does_not_follow_a_person_against_featureless_background(person_depth):
    stabilizer = CameraStabilizer()
    person = np.random.default_rng(44).integers(0, 255, (160, 160, 3), dtype=np.uint8)
    previous = np.full((240, 320, 3), 100, np.uint8)
    previous[40:200, 80:240] = person
    current = np.full_like(previous, 100)
    current[40:200, 90:250] = person
    previous_depth = np.full((240, 320), 3000, np.uint16)
    previous_depth[40:200, 80:240] = person_depth
    current_depth = np.full_like(previous_depth, 3000)
    current_depth[40:200, 90:250] = person_depth
    stabilizer.process(previous, imperfect_depth(previous_depth, noise=True, holes=True), 0)
    output = stabilizer.process(current, imperfect_depth(current_depth, noise=True, holes=True), 1/30)
    assert output is current
    assert stabilizer.status['zoom'] == 1
    assert stabilizer.status['motion_model'] == 'none'


def test_large_unknown_depth_region_does_not_follow_moving_texture():
    stabilizer = CameraStabilizer()
    texture = np.random.default_rng(44).integers(0, 255, (160, 160, 3), dtype=np.uint8)
    previous = np.full((240, 320, 3), 100, np.uint8)
    previous[40:200, 80:240] = texture
    current = np.full_like(previous, 100)
    current[40:200, 90:250] = texture
    previous_depth = np.full((240, 320), 3000, np.uint16)
    previous_depth[40:200, 80:240] = 0
    current_depth = np.full_like(previous_depth, 3000)
    current_depth[40:200, 90:250] = 0
    stabilizer.process(previous, imperfect_depth(previous_depth, noise=True, holes=True), 0)
    output = stabilizer.process(current, imperfect_depth(current_depth, noise=True, holes=True), 1/30)
    assert output is current
    assert stabilizer.status['zoom'] == 1
    assert stabilizer.status['motion_model'] == 'none'


def test_gyro_stabilizes_preview_pitch_without_touching_depth(monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    base, dt = scene(), 1/30
    depth = np.full((240, 320), 1000, np.uint16)
    depth[100:140, 150:170] = 0
    original_depth = depth.copy()
    st.gyro.add(100., [0., 0.3, 0.])
    first = st.process(base, depth, 0, capture_stamp=100.)
    st.gyro.add(100.+dt, [0., 0.3, 0.])
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    projected = lambda angle: cv2.warpPerspective(
        base, k @ cv2.Rodrigues(np.array([0., -angle, 0.]))[0] @ np.linalg.inv(k),
        (320, 240), borderMode=cv2.BORDER_REFLECT_101)
    # Establish visual agreement before a short missing-feature interval.
    st.process(projected(.3*dt), depth, dt, capture_stamp=100.+dt)
    assert st.status['mode'].endswith('_imu')
    st.gyro.add(100.+2*dt, [0., 0.3, 0.])
    monkeypatch.setattr(st, '_motion', lambda *args: None)
    frame = projected(.3*2*dt)
    output = st.process(frame, depth, 2*dt, capture_stamp=100.+2*dt)
    assert st.status['mode'].endswith('_imu')
    assert marker_pose(output)[0] > marker_pose(frame)[0] + 2
    assert abs(marker_pose(output)[0] - marker_pose(first)[0]) < 2
    np.testing.assert_array_equal(depth, original_depth)


def test_calibrated_gyro_can_bridge_only_a_short_visually_validated_dropout(monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    base = scene()
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    def projected(stamp):
        rotation = cv2.Rodrigues(np.array([0., -.3*stamp, 0.]))[0]
        return cv2.warpPerspective(base, k @ rotation @ np.linalg.inv(k),
                                   (320, 240), borderMode=cv2.BORDER_REFLECT_101)
    for t in np.arange(100., 100.401, 0.025):
        st.gyro.add(t, [0, .3, 0])
    st.process(base, None, 0, capture_stamp=100.)
    st.process(projected(1/30), None, 1/30, capture_stamp=100.+1/30)
    assert st.status['mode'].endswith('_imu')
    monkeypatch.setattr(st, '_motion', lambda *args: None)
    monkeypatch.setattr(st, '_translation', lambda *args: None)
    st.process(projected(2/30), None, 2/30, capture_stamp=100.+2/30)
    assert st.status['mode'].endswith('_imu')
    assert st.status['motion_model'] == 'gyro_bridge'
    st.process(projected(.4), None, .4, capture_stamp=100.4)
    assert not st.status['mode'].endswith('_imu')
    assert st.status['motion_model'] != 'gyro_bridge'


def test_small_opposite_yaw_gyro_cannot_bridge_visual_dropout_or_worsen_display(monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    reference = CameraStabilizer(intrinsics())
    base, rate = scene(), .04
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    preview_x, reference_x, models = [], [], []
    for index in range(15):
        stamp = index / 30
        st.gyro.add(100.+stamp, [0., -rate, 0.])
        if index == 12:
            # Exactly three missing visual frames after real small yaw motion.
            for stabilizer in (st, reference):
                monkeypatch.setattr(stabilizer, '_motion', lambda *args: None)
                monkeypatch.setattr(stabilizer, '_translation', lambda *args: None)
        rotation = cv2.Rodrigues(np.array([0., -rate*stamp, 0.]))[0]
        frame = cv2.warpPerspective(base, k @ rotation @ np.linalg.inv(k),
                                   (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = st.process(frame, None, stamp, capture_stamp=100.+stamp)
        expected = reference.process(frame, None, stamp, capture_stamp=100.+stamp)
        preview_x.append(marker_pose(output)[0])
        reference_x.append(marker_pose(expected)[0])
        models.append(st.status['motion_model'])
    assert 'gyro_bridge' not in models[12:]
    # Compare actual displayed pixels, including the fixed crop magnification.
    assert np.linalg.norm(np.diff(preview_x[11:])) <= np.linalg.norm(np.diff(reference_x[11:])) * 1.05 + .05


def test_stationary_zero_gyro_does_not_authorize_a_new_rotation_during_visual_dropout(monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    base = scene()
    for index in range(2):
        stamp = index / 30
        st.gyro.add(100.+stamp, [0., 0., 0.])
        assert st.process(base, None, stamp, capture_stamp=100.+stamp) is base
    monkeypatch.setattr(st, '_motion', lambda *args: None)
    monkeypatch.setattr(st, '_translation', lambda *args: None)
    st.gyro.add(100.+2/30, [0., .3, 0.])
    output = st.process(base, None, 2/30, capture_stamp=100.+2/30)
    assert st.status['motion_model'] != 'gyro_bridge'
    assert not st.status['mode'].endswith('_imu')
    assert output is base
    assert st.status['zoom'] == 1


@pytest.mark.parametrize('reset_action', ['imu_clock_rollback', 'explicit_reset'])
def test_imu_reset_preserves_active_visual_crop_and_continuous_rgb_path(reset_action):
    st, reference, base = CameraStabilizer(intrinsics()), CameraStabilizer(intrinsics()), scene()
    for index in range(18):
        stamp = index / 30
        frame = np.roll(base, index, axis=1)
        if index == 7:
            # Inertial history exists, but this translation is tracked visually.
            assert st.gyro.add(100.+stamp, [0., .3, 0.])
            assert st.status['zoom'] > 1
        if index == 8 and reset_action == 'explicit_reset':
            st.reset_imu()
        imu_stamp = 100.+stamp
        if reset_action == 'imu_clock_rollback' and index >= 8:
            imu_stamp -= 1
        output = st.process(frame, None, stamp, capture_stamp=100.+stamp, imu_stamp=imu_stamp)
        expected = reference.process(frame, None, stamp, capture_stamp=100.+stamp)
        np.testing.assert_array_equal(output, expected)
        if index >= 8:
            assert st.status['zoom'] == reference.status['zoom'] > 1
            assert not st.gyro.samples


def test_uncalibrated_gyro_is_never_used_or_waited_for_even_with_visual_agreement():
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1])
    base = scene()
    for t in np.arange(100., 101.01, .025):
        assert st.add_imu(dict(stamp_ns=round(t*1e9), angular_vel=[0, 0, 0]))
    for index in range(30):
        st.process(base, None, index/30, capture_stamp=100.+index/30)
        assert not st.status['mode'].endswith('_imu')
        assert st.status['imu_used_pct'] == 0
        assert not st.needs_preview_imu(100.+index/30)


def test_calibrated_gyro_cannot_start_blind_compensation_without_visual_validation(monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    monkeypatch.setattr(st, '_motion', lambda *args: None)
    monkeypatch.setattr(st, '_translation', lambda *args: None)
    base = scene()
    for t in np.arange(100., 101.01, .025):
        st.gyro.add(t, [0, .3, 0])
    for index in range(30):
        assert st.process(base, None, index/30, capture_stamp=100.+index/30) is base
        assert not st.status['mode'].endswith('_imu')
        assert st.status['zoom'] == 1


def test_gyro_does_not_interpolate_inside_a_long_sample_gap():
    gyro = GyroBuffer(camera_to_body=[0, 0, 0, 1])
    gyro.add(1., [0, .2, 0])
    gyro.add(1.3, [0, .2, 0])
    assert gyro.rotation(1.11, 1.14) is None


def test_capture_clock_rollback_clears_old_epoch_and_recovers():
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1])
    st.gyro.add(100., [0, 0, 0])
    st.process(scene(), None, 0, capture_stamp=100.)
    st.process(scene(), None, 1/30, capture_stamp=90.)
    assert not st.gyro.samples
    assert st.add_imu(dict(stamp_ns=90010000000, angular_vel=[0, 0, 0]))


@pytest.mark.parametrize('axis', [0, 1, 2])
@pytest.mark.parametrize('dropout', [False, True])
def test_inertial_compensation_reduces_projected_rotation_without_double_correction(axis, dropout, monkeypatch):
    st = CameraStabilizer(intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    frame_index = 0
    if dropout:
        observe_motion = st._motion
        # Three missing frames are 100ms; real visual frames precede every gap.
        monkeypatch.setattr(st, '_motion', lambda *args: None
                            if frame_index % 10 in (4, 5, 6) else observe_motion(*args))
    base, raw, stable, modes, models = scene(), [], [], [], []
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    frequency, amplitude = 1.8, math.radians(2)
    next_sample = 0.
    for i in range(120):
        frame_index = i
        t = i/30
        while next_sample <= t+1e-9:  # 20 Hz, with no future gyro samples.
            rate = np.zeros(3)
            rate[axis] = amplitude*2*math.pi*frequency*math.cos(2*math.pi*frequency*next_sample)
            st.gyro.add(100.+next_sample, rate)
            next_sample += .05
        angle = np.zeros(3)
        angle[axis] = -amplitude*math.sin(2*math.pi*frequency*t)
        image_motion = k @ cv2.Rodrigues(angle)[0] @ np.linalg.inv(k)
        frame = cv2.warpPerspective(base, image_motion, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        output = st.process(frame, None, t, capture_stamp=100.+t)
        raw.append(marker_pose(frame))
        stable.append(marker_pose(output))
        modes.append(st.status['mode'])
        models.append(st.status['motion_model'])
    coordinate = {0: 1, 1: 0, 2: 2}[axis]
    raw_jitter = np.std(np.diff(np.array(raw)[30:, coordinate]))
    stable_jitter = np.std(np.diff(np.array(stable)[30:, coordinate]))
    assert stable_jitter < raw_jitter*.4, (raw_jitter, stable_jitter)
    assert sum(mode.endswith('_imu') for mode in modes) >= math.ceil(.9*len(modes))
    if dropout:
        assert models.count('gyro_bridge') >= 30


def test_visual_roll_uses_the_image_center_with_off_center_intrinsics():
    intr = intrinsics()
    intr.update(ppx=140., ppy=95.)
    with_k, without_k = CameraStabilizer(intr), CameraStabilizer()
    base = scene()
    for i in range(60):
        angle = 3*math.sin(2*math.pi*1.7*i/30)
        transform = cv2.getRotationMatrix2D((159.5, 119.5), angle, 1)
        frame = cv2.warpAffine(base, transform, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        calibrated = with_k.process(frame, None, i/30)
        planar = without_k.process(frame, None, i/30)
        np.testing.assert_allclose(marker_pose(calibrated)[:2], marker_pose(planar)[:2], atol=.5)


def test_crop_constraints_hold_for_random_3d_rotations_and_translations():
    st = CameraStabilizer(intrinsics())
    st._shape = (240, 320)
    st._prepare_camera(st._shape)
    rng = np.random.default_rng(482)
    xx, yy = np.meshgrid(np.linspace(0, 319, 13), np.linspace(0, 239, 9))
    points = np.c_[xx.ravel(), yy.ravel(), np.ones(xx.size)]
    for _ in range(400):
        rotation = cv2.Rodrigues(rng.uniform(-.25, .25, 3))[0]
        shift = rng.uniform(-200, 200, 2)
        matrix, _, _ = st._bounded_transform(rotation, shift)
        source = points @ np.linalg.inv(matrix).T
        assert np.all(source[:, 2] > 0)
        source = source[:, :2]/source[:, 2:]
        assert np.all(source >= 2-1e-7)
        assert np.all(source <= [317+1e-7, 237+1e-7])


def test_filter_uses_capture_interval_instead_of_processing_jitter():
    base = scene()
    regular, delayed = CameraStabilizer(), CameraStabilizer()
    for i in range(90):
        t = i/30
        frame = np.roll(base, round(12*math.sin(2*math.pi*1.8*t)), axis=1)
        expected = regular.process(frame, None, t, capture_stamp=100.+t)
        observed = delayed.process(frame, None, t+.01*math.sin(i*2), capture_stamp=100.+t)
        np.testing.assert_array_equal(observed, expected)


def test_translation_that_fits_the_frame_preserves_requested_rotation():
    st = CameraStabilizer(intrinsics())
    st._shape = (240, 320)
    st._prepare_camera(st._shape)
    rotation = cv2.Rodrigues(np.array([0., .12, 0.]))[0]
    shift = np.array([-300*math.tan(.12), 0.])
    matrix, _, applied = st._bounded_transform(rotation, shift)
    np.testing.assert_allclose(applied, rotation, atol=1e-9)
    points = np.array([[0, 0, 1], [319, 0, 1], [0, 239, 1], [319, 239, 1.]]) @ np.linalg.inv(matrix).T
    points = points[:, :2]/points[:, 2:]
    assert np.all(points >= 2) and np.all(points <= [317, 237])


@pytest.mark.parametrize('roll', [0., 1e-5])
def test_vertical_crop_limit_preserves_small_horizontal_compensation(roll):
    st = CameraStabilizer(intrinsics())
    st._shape = (240, 320)
    st._prepare_camera(st._shape)
    rotation = cv2.Rodrigues(np.array([0., 0., roll]))[0]
    matrix, correction, _ = st._bounded_transform(rotation, np.array([3., 100.]))
    # A vertical footfall must not release an unrelated, in-budget X correction.
    center = st._center[None, :2]
    displayed = (st._project(matrix, center)[0] - center[0]) / st._zoom
    remembered = st._project(correction, center)[0] - center[0]
    assert st._crop_limited
    assert displayed[0] == pytest.approx(3., abs=1e-3)
    assert remembered[0] == pytest.approx(3., abs=1e-3)


def test_stopped_horizontal_pan_does_not_reverse_on_vertical_footfalls():
    st, base = CameraStabilizer(), cv2.resize(scene(), (640, 480))
    depth = np.full((480, 640), 3000, np.uint16)
    raw_x, preview_x, models, limited = [], [], [], []
    for index in range(65):
        stamp = index / 30
        x = min(index, 30)
        y = 45 * math.sin(2 * math.pi * 1.8 * max(0., stamp - 1))
        frame = cv2.warpAffine(base, np.float32([[1, 0, x], [0, 1, y]]),
                               (640, 480), borderMode=cv2.BORDER_REFLECT_101)
        output = st.process(frame, depth, stamp)
        raw_x.append(marker_pose(frame)[0])
        preview_x.append(marker_pose(output)[0])
        models.append(st.status['motion_model'])
        limited.append(st.status['crop_limited'])
    # Ignore the horizontal pan itself: X is now stationary while Y hits the crop.
    assert min(np.diff(raw_x[31:61])) > -.2
    assert models[31:61].count('background_flow') == 30
    assert any(limited[31:61])
    assert min(np.diff(preview_x[31:61])) > -.2


@pytest.mark.parametrize('yaw', [-.01, .01])
def test_vertical_crop_limit_preserves_horizontal_rotation_at_the_view_center(yaw):
    st = CameraStabilizer(intrinsics())
    st._shape = (240, 320)
    st._prepare_camera(st._shape)
    rotation = cv2.Rodrigues(np.array([0., yaw, 0.]))[0]
    shift, center = np.array([0., 100.]), st._center[None, :2]
    expected = st._project(st._matrix(rotation, shift), center)[0] - center[0]
    matrix, correction, _ = st._bounded_transform(rotation, shift)
    displayed = (st._project(matrix, center)[0] - center[0]) / st._zoom
    remembered = st._project(correction, center)[0] - center[0]
    assert st._crop_limited
    assert displayed[0] == pytest.approx(expected[0], abs=1e-3)
    assert remembered[0] == pytest.approx(expected[0], abs=1e-3)


def brown_intrinsics():
    return dict(intrinsics(), model="brown_conrady", coeffs=[-.2, .03, .002, -.001, .005])


def test_camera_gyro_uses_optical_axes_without_reapplying_the_body_mount():
    st = CameraStabilizer(intrinsics(), imu_time_offset_s=.02)
    assert st.add_imu(dict(stamp_ns=1_000_000_000, angular_vel=[3, 2, 1]))
    samples = [dict(stamp_ns=round(t*1e9), angular_vel=[.1, .2, .3])
               for t in np.arange(10., 10.101, .005)]
    assert st.add_camera_imu(samples) == len(samples)
    assert len(st.gyro.samples) == len(samples)  # Old body-clock history is gone.
    np.testing.assert_allclose(st.gyro.samples[0][1], [.1, .2, .3])
    expected = cv2.Rodrigues(-np.array([.1, .2, .3])*.05)[0]
    np.testing.assert_allclose(st.gyro.rotation(10.02, 10.07), expected, atol=1e-9)
    assert not st.add_imu(dict(stamp_ns=11_000_000_000, angular_vel=[3, 2, 1]))
    assert st.add_camera_imu([dict(stamp_ns=10_105_000_000, angular_vel=[.1, .2, .3])]) == 1
    st.process(scene(), None, 0, capture_stamp=10.02)
    assert st.status["imu_source"] == "d435i"
    assert st.status["imu_sync"] == "sensor_clock"


def test_brown_projection_matches_opencv_and_static_preview_is_exact():
    st = CameraStabilizer(brown_intrinsics())
    base = scene()
    assert st.process(base, None, 0) is base
    pixels = np.array([[3., 5.], [100., 200.], [318., 239.], [159., 119.]])
    normalized = np.c_[(pixels[:, 0]-159.5)/300., (pixels[:, 1]-119.5)/301., np.ones(4)]
    expected, _ = cv2.projectPoints(normalized, np.zeros(3), np.zeros(3), st._k, st._distortion)
    np.testing.assert_allclose(st._distort(pixels), expected.reshape(-1, 2), atol=1e-9)
    np.testing.assert_allclose(st._undistort(st._distort(pixels)), pixels, atol=1e-6)
    for index in range(1, 5):
        assert st.process(base, None, index/30) is base
    assert st.status["gyro_geometry"]


@pytest.mark.parametrize("model", ["ftheta", "unknown", "kannala_brandt4"])
@pytest.mark.parametrize("zero_coefficients", [False, True])
def test_unsupported_lens_models_use_visual_motion_instead_of_false_gyro(model, zero_coefficients):
    intr = dict(brown_intrinsics(), model=model)
    if zero_coefficients:
        intr["coeffs"] = [0.]*5  # Fisheye with zero polynomial terms is not pinhole.
    st = CameraStabilizer(intr)
    st.add_camera_imu([dict(stamp_ns=t, angular_vel=[0, .2, 0])
                       for t in (100_000_000_000, 100_035_000_000)])
    base = scene()
    assert st.process(base, None, 0, capture_stamp=100.) is base
    frame = np.roll(base, 4, axis=0)
    output = st.process(frame, None, 1/30, capture_stamp=100.+1/30)
    assert not st.status["gyro_geometry"]
    assert st.status["imu_frame"] == "no_intrinsics"
    assert not st.status["mode"].endswith("_imu")
    assert abs(marker_pose(output)[1]-marker_pose(base)[1]) < 2


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_camera_gyro_reduces_actual_brown_distorted_rotation(axis):
    st = CameraStabilizer(brown_intrinsics())
    base, raw, stable, used = scene(), [], [], []
    h, w = base.shape[:2]
    yy, xx = np.indices((h, w), dtype=np.float32)
    k = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
    rays = cv2.undistortPoints(np.c_[xx.ravel(), yy.ravel()].reshape(-1, 1, 2),
                               k, np.array(brown_intrinsics()["coeffs"]))
    rays = np.c_[rays.reshape(-1, 2), np.ones(h*w)]
    amplitude, frequency, next_sample = math.radians(2), 1.8, 0.
    for index in range(90):
        t = index/30
        samples = []
        while next_sample <= t+1e-9:
            rate = np.zeros(3)
            rate[axis] = amplitude*2*math.pi*frequency*math.cos(2*math.pi*frequency*next_sample)
            samples.append(dict(stamp_ns=round((100.+next_sample)*1e9), angular_vel=rate))
            next_sample += .005  # D435i 200 Hz, no future sample.
        st.add_camera_imu(samples)
        angle = np.zeros(3)
        angle[axis] = -amplitude*math.sin(2*math.pi*frequency*t)
        source = rays @ cv2.Rodrigues(angle)[0] @ k.T
        source = (source[:, :2]/source[:, 2:]).reshape(h, w, 2).astype(np.float32)
        frame = cv2.remap(base, source, None, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REFLECT_101)
        output = st.process(frame, None, t, capture_stamp=100.+t)
        raw.append(marker_pose(frame))
        stable.append(marker_pose(output))
        used.append(st.status["mode"].endswith("_imu"))
    coordinate = {0: 1, 1: 0, 2: 2}[axis]
    raw_jitter = np.std(np.diff(np.array(raw)[30:, coordinate]))
    stable_jitter = np.std(np.diff(np.array(stable)[30:, coordinate]))
    assert stable_jitter < raw_jitter*.4, (raw_jitter, stable_jitter)
    assert sum(used) >= .9*len(used)


@pytest.mark.parametrize("model", ["brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"])
def test_brown_compensation_uses_one_sampling_pass_and_keeps_all_pixels_inside_source(model, monkeypatch):
    st = CameraStabilizer(dict(brown_intrinsics(), model=model))
    image = np.full((240, 320, 3), 100, np.uint8)
    assert st.process(image, None, 0) is image
    remap, calls = cv2.remap, []
    def sampled(color, source, unused, interpolation):
        calls.append((color, source))
        assert source.dtype == np.float32
        assert source.min() >= 2-1e-4
        assert np.all(source <= [317+1e-4, 237+1e-4])
        return remap(color, source, unused, interpolation)
    monkeypatch.setattr(cv2, "remap", sampled)
    def forbidden(*args, **kwargs):
        raise AssertionError("BGR must not be undistorted and warped separately")
    monkeypatch.setattr(cv2, "warpPerspective", forbidden)
    rng = np.random.default_rng(51)
    for _ in range(30):
        rotation = cv2.Rodrigues(rng.uniform(-.2, .2, 3))[0]
        matrix, _, _ = st._bounded_transform(rotation, rng.uniform(-120, 120, 2))
        output = st._render(image, matrix)
        assert output.min() > 0
    assert len(calls) == 30
    assert all(color is image for color, _ in calls)


@pytest.mark.parametrize("model", ["modified_brown_conrady", "inverse_brown_conrady"])
def test_sdk_brown_variants_use_the_sdk_projection_and_round_trip(model):
    intr = dict(brown_intrinsics(), model=model)
    st = CameraStabilizer(intr)
    st.process(scene(), None, 0)
    pixels = np.array([[0., 0.], [319., 0.], [0., 239.], [319., 239.], [80., 190.]])
    reference = []
    # Scalar reference transcribed from librealsense rs2_project_point_to_pixel;
    # inverse Brown deliberately uses the SDK convention, not cv2.projectPoints.
    for u, v in pixels:
        x, y = (u-intr["ppx"])/intr["fx"], (v-intr["ppy"])/intr["fy"]
        r2 = x*x+y*y
        radial = 1+intr["coeffs"][0]*r2+intr["coeffs"][1]*r2*r2+intr["coeffs"][4]*r2*r2*r2
        x, y = x*radial, y*radial
        dx = x+2*intr["coeffs"][2]*x*y+intr["coeffs"][3]*(r2+2*x*x)
        dy = y+2*intr["coeffs"][3]*x*y+intr["coeffs"][2]*(r2+2*y*y)
        reference.append([dx*intr["fx"]+intr["ppx"], dy*intr["fy"]+intr["ppy"]])
    distorted = st._distort(pixels)
    rendered = st._distort_render(pixels)
    np.testing.assert_allclose(distorted, reference, atol=1e-9)
    assert rendered.dtype == np.float32
    np.testing.assert_allclose(rendered, distorted, atol=1e-3)
    np.testing.assert_allclose(st._undistort(distorted), pixels, atol=1e-6)
    assert st._calibrated_k


@pytest.mark.parametrize("model", ["brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"])
def test_float32_render_projection_tracks_exact_projection_at_640x480(model):
    intr = dict(brown_intrinsics(), width=640, height=480, fx=603.7, fy=598.2,
                ppx=323.2, ppy=234.7, model=model)
    st = CameraStabilizer(intr)
    st.process(np.zeros((480, 640, 3), np.uint8), None, 0)
    rng = np.random.default_rng(2026)
    pixels = np.column_stack((rng.uniform(0, 639, 10000), rng.uniform(0, 479, 10000)))
    exact = st._distort(pixels)
    rendered = st._distort_render(pixels)
    assert rendered.dtype == np.float32
    assert np.max(np.abs(exact-rendered)) < 1e-3


def test_distorted_motion_does_not_apply_phase_correlation_in_the_wrong_pixel_coordinates(monkeypatch):
    st = CameraStabilizer(brown_intrinsics())
    st.process(scene(), None, 0)
    monkeypatch.setattr(st, "_motion", lambda *args: None)
    frame = np.roll(scene(), 8, axis=1)
    assert st.process(frame, None, 1/30) is frame
    assert st.status["motion_model"] == "none"


@pytest.mark.parametrize("model", ["brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"])
@pytest.mark.parametrize("shape", [(480, 640), (360, 640), (241, 319)])
def test_fixed_crop_map_is_exact_and_samples_every_new_frame(model, shape, monkeypatch):
    h, w = shape
    intr = dict(brown_intrinsics(), width=w, height=h, fx=w*.94, fy=w*.93,
                ppx=w*.51, ppy=h*.47, model=model)
    st = CameraStabilizer(intr)
    st.process(np.zeros((h, w, 3), np.uint8), None, 0)
    matrix, _, _ = st._bounded_transform(np.eye(3), np.array([5., 0.]))
    crop = np.diag([st._zoom, st._zoom, 1.])
    crop[:2, 2] = (1-st._zoom)*st._center[:2]
    calls, remap = [], cv2.remap
    def sampled(color, source, unused, interpolation):
        calls.append(source)
        return remap(color, source, unused, interpolation)
    monkeypatch.setattr(cv2, "remap", sampled)
    first = st._render(np.full((h, w, 3), 30, np.uint8), crop)
    second = st._render(np.full((h, w, 3), 190, np.uint8), crop)
    y, x = np.indices((h, w))
    expected = np.stack((x, y), axis=-1)
    expected = (expected-st._center[:2])/st._zoom+st._center[:2]
    np.testing.assert_allclose(calls[0], expected, atol=4e-5)
    assert calls[0] is calls[1] and st._map_cached
    assert np.all(first == 30) and np.all(second == 190)
    assert st._render_path == "crop"
    st._render(np.full((h, w, 3), 60, np.uint8), matrix)
    assert st._render_path == "lens_remap" and not st._map_cached
    assert calls[2] is not calls[1]  # Resume compensation on the first motion frame.


def test_lens_map_cache_invalidates_transform_zoom_and_intrinsics(monkeypatch):
    st = CameraStabilizer(brown_intrinsics())
    image = scene()
    st.process(image, None, 0)
    project, calls = st._distort_render, []
    def counted(points):
        calls.append(len(points))
        return project(points)
    monkeypatch.setattr(st, "_distort_render", counted)
    first, _, _ = st._bounded_transform(np.eye(3), np.array([3., 0.]))
    st._render(image, first)
    changed = np.clip(image.astype(int)+15, 0, 255).astype(np.uint8)
    output = st._render(changed, first)
    assert st._map_cached and len(calls) == 1
    assert np.mean(output.astype(float)-st._render(image, first)) > 14
    second, _, _ = st._bounded_transform(np.eye(3), np.array([4., 0.]))
    st._render(image, second)
    assert not st._map_cached and len(calls) == 2
    st._zoom = 1.2
    st._render(image, second)
    assert not st._map_cached and len(calls) == 3
    st._intrinsics = dict(brown_intrinsics(), ppx=163.)
    st._prepare_camera((240, 320))
    st._render(image, second)
    assert not st._map_cached and len(calls) == 4


def test_rest_uses_cached_crop_without_changing_fov_and_exits_on_first_motion():
    st = CameraStabilizer(brown_intrinsics())
    base = scene()
    for i in range(160):
        frame = np.roll(base, min(i, 6), axis=1)
        st.process(frame, None, i/30)
    assert st.status["render_path"] == "crop"
    assert st.status["render_map_cached"]
    zoom = st.status["zoom"]
    st.process(np.roll(base, 10, axis=1), None, 160/30)
    assert st.status["render_path"] == "lens_remap"
    assert st.status["zoom"] == zoom


@pytest.mark.parametrize("reason", ["tracking_lost", "gyro_moving"])
def test_tracking_loss_and_nonzero_gyro_cannot_enter_stationary_fast_path(reason, monkeypatch):
    st = CameraStabilizer(brown_intrinsics(), camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    base = scene()
    st.process(base, None, 0)
    st.process(np.roll(base, 4, axis=1), None, 1/30)
    st._quiet_s = 1.
    st.gyro.rotation = lambda *args: cv2.Rodrigues(np.array([0., .01, 0.]))[0]
    monkeypatch.setattr(st, "_motion", lambda *args: None if reason == "tracking_lost" else np.zeros(3))
    monkeypatch.setattr(st, "_translation", lambda *args: None)
    st.process(base, None, 2/30)
    assert st._quiet_s == 0
    assert st.status["render_path"] != "crop"


@pytest.mark.parametrize("model", ["brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"])
def test_stationary_display_snap_is_below_a_tenth_source_pixel_and_keeps_internal_state(model):
    st = CameraStabilizer(dict(brown_intrinsics(), model=model))
    st.process(scene(), None, 0)
    st._quiet_s = 1.
    matrix, state, rotation = st._bounded_transform(np.eye(3), np.array([3., 0.]))
    matrix, state, rotation = st._bounded_transform(
        cv2.Rodrigues(np.array([.00001, -.00002, .00001]))[0], np.array([.01, -.01]))
    st._correction, st._rotation = state.copy(), rotation.copy()
    snapped = st._rest_matrix(matrix)
    assert not np.array_equal(snapped, matrix)
    y, x = np.indices((240, 320))
    pixels = np.column_stack((x.ravel(), y.ravel()))
    crop_source = st._project(np.linalg.inv(snapped), pixels)
    full_source = st._distort(st._project(
        np.linalg.inv(matrix) @ snapped, st._undistort(crop_source)))
    assert np.max(np.linalg.norm(full_source-crop_source, axis=1)) < .1
    np.testing.assert_array_equal(st._correction, state)
    np.testing.assert_array_equal(st._rotation, rotation)


def mock_correspondences(st, old, new, monkeypatch, depths=None):
    points = np.asarray(old, np.float32).reshape(-1, 1, 2)
    current = np.asarray(new, np.float32).reshape(-1, 1, 2)
    monkeypatch.setattr(st, "_features", lambda: points)
    calls = []
    def tracked(*args, **kwargs):
        calls.append(1)
        return (current if len(calls) % 2 else points, np.ones((len(points), 1), np.uint8), None)
    monkeypatch.setattr(cv2, "calcOpticalFlowPyrLK", tracked)
    if depths is not None:
        st._previous_depth = np.zeros(st._previous.shape, np.uint16)
        xy = np.rint(old).astype(int)
        st._previous_depth[xy[:, 1], xy[:, 0]] = depths


@pytest.mark.parametrize("fps", [15, 20, 30])
@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("wrong_sign", [False, True])
def test_gyro_direction_is_checked_when_translation_cancels_mean_rotation(fps, axis, wrong_sign, monkeypatch):
    st = CameraStabilizer(intrinsics())
    st.process(scene(), None, 0)
    y, x = np.meshgrid(np.linspace(20, 220, 7), np.linspace(20, 300, 9))
    old = np.column_stack((x.ravel(), y.ravel()))
    angle = np.zeros(3)
    angle[axis] = .035*30/fps
    rotation = cv2.Rodrigues(angle)[0]
    projected = st._project(st._k @ rotation @ st._ki, old)
    offset = -.85*np.median(projected-old, axis=0)
    new = projected+offset
    assert np.median(np.linalg.norm(new-old, axis=1)) < np.linalg.norm(offset)
    mock_correspondences(st, old, new, monkeypatch)
    st._gyro_step = rotation.T if wrong_sign else rotation
    motion = st._motion(st._previous.copy(), 1., 100.)
    assert motion is not None
    if wrong_sign:
        assert st._accepted_gyro is None and st._last_gyro_support == -math.inf
    else:
        np.testing.assert_array_equal(st._accepted_gyro, rotation)
        np.testing.assert_allclose(motion[:2], offset, atol=1e-4)
        assert st._last_gyro_support == 100.


def test_translation_only_does_not_grant_new_directional_gyro_evidence(monkeypatch):
    st = CameraStabilizer(intrinsics())
    st.process(scene(), None, 0)
    y, x = np.meshgrid(np.linspace(20, 220, 7), np.linspace(20, 300, 9))
    old = np.column_stack((x.ravel(), y.ravel()))
    mock_correspondences(st, old, old+[1., 0.], monkeypatch)
    st._gyro_step = cv2.Rodrigues(np.array([0., .035, 0.]))[0]
    assert st._motion(st._previous.copy(), 1., 100.) is not None
    assert st._accepted_gyro is None and st._last_gyro_support == -math.inf


@pytest.mark.parametrize("wrong_sign", [False, True])
def test_layered_depth_validates_rotation_during_translation_parallax(wrong_sign, monkeypatch):
    st = CameraStabilizer(dict(intrinsics(), fx=285., fy=284.))
    st.process(scene(), None, 0)
    rng = np.random.default_rng(812)
    old = rng.uniform([20, 18], [300, 222], (140, 2)).astype(np.float32)
    depth = np.rint(1000*rng.uniform(.8, 4.5, len(old))).astype(np.uint16)
    rotation = cv2.Rodrigues(np.array([0., .023, 0.]))[0]
    points = np.c_[old, np.ones(len(old))] @ st._ki.T * depth[:, None]
    moved = (points @ rotation.T+[-50., 0., 0.]) @ st._k.T
    new = moved[:, :2]/moved[:, 2:]
    mock_correspondences(st, old, new, monkeypatch, depth)
    st._gyro_step = rotation.T if wrong_sign else rotation
    motion = st._motion(st._previous.copy(), 1., 100.)
    assert motion is not None
    if wrong_sign:
        assert not st._depth_motion and st._accepted_gyro is None
    else:
        assert st._depth_motion
        np.testing.assert_array_equal(st._accepted_gyro, rotation)
        assert st._last_gyro_support == 100.


@pytest.mark.parametrize("rate", [.05, .1, .2])
def test_real_lk_pure_translation_rejects_gyro_with_matching_mean_flow(rate):
    st = CameraStabilizer(dict(intrinsics(), fx=285., fy=284.),
                          camera_to_body=[0, 0, 0, 1], imu_calibrated=True)
    base = scene()
    for index in range(20):
        stamp = index/30
        st.gyro.add(100.+stamp, [0., -rate, 0.])
        st.process(np.roll(base, 3*index, axis=1), None, stamp, capture_stamp=100.+stamp)
        assert st._accepted_gyro is None
        assert st._last_gyro_support == -math.inf


@pytest.mark.parametrize("model", ["brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"])
@pytest.mark.parametrize("shape", [(480, 640), (360, 640), (241, 319)])
def test_sparse_lens_coordinates_match_dense_geometry_with_one_image_sample(model, shape, monkeypatch):
    h, w = shape
    st = CameraStabilizer(dict(brown_intrinsics(), width=w, height=h,
        fx=.86156*w, fy=1.20854*h, ppx=.43484*w, ppy=.54417*h, model=model))
    frame = np.full((h, w, 3), 100, np.uint8)
    st.process(frame, None, 0)
    y, x = np.indices((h, w))
    pixels = np.column_stack((x.ravel(), y.ravel()))
    captured, remap = [], cv2.remap
    def sampled(color, source, unused, interpolation):
        captured.append(source.copy())
        assert color is frame  # Coordinates can be interpolated, BGR only once.
        return remap(color, source, unused, interpolation)
    monkeypatch.setattr(cv2, "remap", sampled)
    rng = np.random.default_rng(904)
    for _ in range(12):
        rotation = cv2.Rodrigues(rng.uniform(-.2, .2, 3))[0]
        matrix, _, _ = st._bounded_transform(rotation, rng.uniform(-120, 120, 2))
        crop = np.diag([st._zoom, st._zoom, 1.])
        crop[:2, 2] = (1-st._zoom)*st._center[:2]
        crop_pixels = st._center[:2]+(pixels-st._center[:2])/st._zoom
        dense = st._distort(st._project(np.linalg.inv(matrix) @ crop, st._undistort(crop_pixels)))
        output = st._render(frame, matrix)
        assert output.min() == 100
        sampled_map = captured[-1].reshape(-1, 2)
        assert np.max(np.abs(sampled_map-dense)) < .02
        assert sampled_map.min() >= 2
        assert np.all(sampled_map <= [w-3, h-3])
    assert len(captured) == 12


@pytest.mark.parametrize("roll", [-.01, .01])
def test_vertical_crop_saturation_preserves_a_rotation_that_fits(roll):
    st = CameraStabilizer(intrinsics())
    st.process(scene(), None, 0)
    rotation = cv2.Rodrigues(np.array([0., 0., roll]))[0]
    center = st._center[None, :2]
    for y in [0., 10., 20., 40., 100., 20., 0., -20., -100.]:
        matrix, _, _ = st._bounded_transform(rotation, np.array([3., y]))
        crop = np.diag([st._zoom, st._zoom, 1.])
        crop[:2, 2] = (1-st._zoom)*st._center[:2]
        display = np.linalg.inv(crop) @ matrix
        np.testing.assert_allclose(display[:2, :2], (st._k @ rotation @ st._ki)[:2, :2], atol=1e-10)
        expected = st._project(st._matrix(rotation, np.array([3., 0.])), center)[0, 0]
        assert st._project(display, center)[0, 0] == pytest.approx(expected, abs=1e-3)
        source = st._project(np.linalg.inv(matrix), st._corners[:, :2])
        assert source.min() >= 2-1e-7 and np.all(source <= [317+1e-7, 237+1e-7])


def test_weak_directional_continuation_does_not_refresh_the_bridge_deadline(monkeypatch):
    st = CameraStabilizer(intrinsics())
    st.process(scene(), None, 0)
    y, x = np.meshgrid(np.linspace(20, 220, 7), np.linspace(20, 300, 9))
    old = np.column_stack((x.ravel(), y.ravel()))
    for stamp, angle, expected in [(100., .01, True), (100.1, .0001, True), (100.2, .0001, False)]:
        rotation = cv2.Rodrigues(np.array([0., 0., angle]))[0]
        new = st._project(st._k @ rotation @ st._ki, old)
        mock_correspondences(st, old, new, monkeypatch)
        st._gyro_step, st._accepted_gyro = rotation, None
        assert st._motion(st._previous.copy(), 1., stamp) is not None
        assert (st._accepted_gyro is not None) is expected
        assert st._last_gyro_support == 100.
