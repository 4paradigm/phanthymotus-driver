"""Measure the rendered preview from synthetic RGB-D, without ROS or an SDK."""
import math

import cv2
import numpy as np
import pytest

from noetix.bumi.camera_stabilization import CameraStabilizer

K = np.array([[300., 0, 159.5], [0, 301., 119.5], [0, 0, 1.]])
INTR = dict(width=320, height=240, fx=300., fy=301., ppx=159.5, ppy=119.5)
BROWN = dict(INTR, model='brown_conrady', coeffs=[-.2, .03, .002, -.001, .005])


def texture(shape=(240, 320), seed=12):
    noise = np.random.default_rng(seed).integers(50, 200, shape, dtype=np.uint8)
    return cv2.cvtColor(cv2.GaussianBlur(noise, (3, 3), 0), cv2.COLOR_GRAY2BGR)


@pytest.mark.parametrize('fps', [15, 20, 30])
@pytest.mark.parametrize('width', [320, 640])
def test_walking_and_finite_crop(fps, width):
    size = width, width*3//4
    st, base = CameraStabilizer(), texture(size[::-1])
    cv2.circle(base, (width//2, size[1]//2), 7, (0, 0, 255), -1)
    depth = np.full(size[::-1], 3000, np.uint16)
    depth[10::20, 10::20] = 0
    raw, stable, limited = [], [], []
    for i in range(4*fps):
        t = i/fps
        x, y = 18*math.sin(3.2*math.pi*t), 22*math.sin(3.6*math.pi*t)
        frame = cv2.warpAffine(base, np.float32([[1, 0, x], [0, 1, y]]), size, borderMode=cv2.BORDER_REFLECT_101)
        original = frame.copy()
        output = st.process(frame, depth, t)
        np.testing.assert_array_equal(frame, original)
        assert output.shape == frame.shape and output.dtype == frame.dtype
        assert min(output[[0, -1]].min(), output[:, [0, -1]].min()) > 0
        raw.append([x, y])
        stable.append(np.mean(np.argwhere(output[:, :, 2] > 220), axis=0)[::-1])
        if i >= fps:
            limited.append(st.status['crop_limited'])
            assert st.status['zoom'] == pytest.approx(1/.88, abs=.001)
    def jitter(path):
        return np.std(np.diff(path[fps:], axis=0), axis=0)
    assert any(limited) == (width == 320)
    assert np.all(jitter(stable) < jitter(raw)*(.45 if width == 640 else 1.))


@pytest.mark.parametrize('fps, gyro', [(15, False), (30, True)])
def test_turn_retains_speed_and_damps_shake(fps, gyro):
    # Render a cylindrical panorama through a Brown lens with 2 Hz yaw jitter.
    st, panorama = CameraStabilizer(BROWN), texture((440, 1000), 3621)
    xy = np.indices((240, 320), dtype=np.float32)[::-1].reshape(2, -1).T.copy()
    rays = cv2.undistortPoints(xy, K, np.array(BROWN['coeffs']))
    u, v = rays.reshape(240, 320, 2).transpose(2, 0, 1)
    speed, amp, freq = math.radians(20), 4/300, 4*math.pi
    steps, limited, used = [], [], []
    sample = 0
    for i in range(3*fps+1):
        t = i/fps
        yaw = speed*t+amp*math.sin(freq*t)
        frame = cv2.remap(panorama, 675+300*(np.arctan(u)-yaw), 220+300*v/np.hypot(u, 1.), cv2.INTER_CUBIC)
        if gyro:
            while sample/200 <= t:
                rate = speed+amp*freq*math.cos(freq*sample/200)
                st.gyro.extend([(100.+sample/200, [0, -rate, 0])])
                sample += 1
        else:
            st.reset_imu()
        view = st.process(frame, None, t, capture_stamp=100+t)[60:180, 80:240, 0].astype(np.float32)
        if i > fps:
            steps.append(cv2.phaseCorrelate(previous, view)[0][0])
            limited.append(st.status['crop_limited'])
            used.append(st.status['imu_frame'] == 'used')
        previous = view
    expected = speed*300/.88/fps
    assert np.mean(steps) == pytest.approx(expected, rel=.06)
    assert np.std(steps) < .18*expected and np.mean(limited) <= .1
    assert np.mean(used) >= .9 if gyro else not any(used)


@pytest.mark.parametrize('model', ['brown_conrady', 'modified_brown_conrady', 'inverse_brown_conrady'])
@pytest.mark.parametrize('size', [(640, 480), (319, 241)])
def test_single_pass_distorted_crop_and_bounds(model, size, monkeypatch):
    w, h = size
    st = CameraStabilizer(dict(BROWN, width=w, height=h, fx=.86*w, fy=1.2*h, ppx=.43*w, ppy=.54*h, model=model))
    base, remap, maps = texture((h, w)), cv2.remap, []
    assert st.process(base, None, 0) is base

    def sample(image, source, *args):
        assert image is base
        maps.append(source)
        return remap(image, source, *args)

    monkeypatch.setattr(cv2, 'remap', sample)
    rng = np.random.default_rng(904)
    pixels = np.indices((h, w))[::-1].reshape(2, -1).T
    for _ in range(4):
        rot = cv2.Rodrigues(rng.uniform(-.2, .2, 3))[0]
        matrix, _, _ = st._bounded_transform(rot, rng.uniform(-120, 120, 2))
        st._render(base, matrix)
        source = maps[-1].reshape(-1, 2)
        assert source.min() >= 2 and np.all(source <= [w-3, h-3])
        cropped = st._center[:2]+(pixels-st._center[:2])*.88
        rays = st._undistort(cropped)
        np.testing.assert_allclose(st._distort(rays), cropped, atol=1e-5)
        dense = st._distort(st._project(np.linalg.inv(matrix) @ st._crop, rays))
        assert np.max(np.abs(source-dense)) < .02
    assert len(maps) == 4


@pytest.mark.parametrize('model', [INTR, BROWN])
@pytest.mark.parametrize('direction', [-1, 1])
def test_rolled_turn_keeps_vertical_compensation_at_side_limit(model, direction):
    st, frame = CameraStabilizer(model), texture()
    st.process(frame, None, 0)
    roll = cv2.Rodrigues(np.array([0., 0., direction*math.radians(2)]))[0]
    offsets = []
    for x in (12., 14., 15., 16., 18., 22.):
        matrix, _, _ = st._bounded_transform(roll, np.array([direction*x, 6.]))
        offsets.append((st._project(matrix, st._center[None])[0]-st._center)*.88)
        assert st._render(frame, matrix).min() > 0
    assert st._crop_limited
    assert min(y for x, y in offsets) > 5.5
    assert abs(offsets[-1][0]) > 12.


@pytest.mark.parametrize('direction', [-1, 0, 1])
def test_only_visually_verified_gyro_bridges_short_dropouts(direction, monkeypatch):
    st, base = CameraStabilizer(INTR), texture()
    st.gyro.extend((100.+i/200, [0, .3, 0]) for i in range(81))
    for i in (0, 1, 2, 12):
        if i == 2:
            monkeypatch.setattr(st, '_motion', lambda *args: None)
            monkeypatch.setattr(st, '_translation', lambda *args: None)
        rotation = cv2.Rodrigues(np.array([0., -.01*i*direction, 0.]))[0]
        frame = cv2.warpPerspective(base, K @ rotation @ np.linalg.inv(K), (320, 240))
        out = st.process(frame, None, i/30, capture_stamp=100.+i/30)
        assert (st.status['motion_model'] == 'gyro_bridge') == (i == 2 and direction == 1)
        if direction == 0:
            assert out is frame


@pytest.mark.parametrize('near', [0, 500, 2900])
def test_moving_foreground_on_featureless_background(near):
    st, person = CameraStabilizer(), texture((160, 160))
    for i in range(2):
        frame = np.full((240, 320, 3), 100, np.uint8)
        depth = np.full(frame.shape[:2], 3000, np.uint16)
        region = np.s_[40:200, 80+10*i:240+10*i]
        frame[region], depth[region] = person, near
        depth[10::20, 10::20] = 0
        assert st.process(frame, depth, i/30) is frame


def test_rest_cache_keeps_fresh_pixels_and_resets_only_on_visual_discontinuity():
    st, base = CameraStabilizer(BROWN), texture()
    assert st.process(base, None, 0) is base
    moved = np.roll(base, 6, axis=1)
    for i in range(1, 150):
        st.reset_imu()
        output = st.process(moved, None, i/30)
        assert st.status['zoom'] > 1
    assert st.status['render_path'] == 'crop' and st.status['render_map_cached']
    assert st.process(moved+10, None, 5.).mean() > output.mean()+9
    assert st.process(base, None, 0.) is base
