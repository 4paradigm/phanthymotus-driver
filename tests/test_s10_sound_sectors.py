"""Offline S10 four-sector tests using synthetic delays, PCM and timestamps."""

import wave

import numpy as np
import pytest
from deep_robotics.s10_pro import sound_direction as doa
from deep_robotics.s10_pro.sound_direction_sectors import SectorDetector
from deep_robotics.s10_pro.tools.calibrate_sound_direction import calibrate

DEVICE = "hw:CARD=Speaker,DEV=0"
TEMPLATES = {"front": [-2, 0], "right": [0, -2], "back": [2, 0], "left": [2, 2]}
PROFILE = {"mode": "four_sectors", "device": DEVICE, "channels": 6, "sample_rate": 16000,
           "mic_channels": [1, 2, 3], "templates": TEMPLATES}
EPOCH = 1_800_000_000_000_000
BLOCK_US = doa.WINDOW * 1_000_000 // doa.RATE


def recording(delays, active=24, seed=18):
    """Twelve background blocks, then a delayed source with independent ADC noise."""
    rng = np.random.default_rng(seed)
    pcm = rng.normal(0, 95, ((12 + active) * doa.WINDOW, 6))
    source = rng.normal(0, 1500, active * doa.WINDOW)
    for channel, lag in enumerate([0, *delays]):
        pcm[12 * doa.WINDOW:, channel] += np.roll(source, lag)
    # The duplicate and silent tracks are outside the selected microphone set.
    pcm[:, 3] = pcm[:, 2]
    pcm[:, 4:] = 0
    return pcm.astype("<i2")


def stream(estimator, pcm, epoch=EPOCH):
    events = []
    for i, frame in enumerate(pcm.reshape(-1, doa.FRAME, 6)):
        start = epoch + i * doa.FRAME_US
        event = estimator.push(frame.tobytes(), start, start + doa.FRAME_US)
        if event is not None:
            events.append(event)
    return events


@pytest.mark.parametrize("spatial", [False, True])
@pytest.mark.parametrize("sector,angle", [("front", 0), ("left", 90), ("back", 180), ("right", -90)])
def test_sector_centers_and_nonoverlapping_audio_windows(sector, angle, spatial):
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": spatial}, DEVICE, 6)
    events = stream(estimator, recording(TEMPLATES[sector]))
    # Each result needs two independent six-block votes following the baseline.
    assert len(events) == 36
    for i, event in enumerate(events, 1):
        if i not in (24, 36):
            assert event == {"state": "no_event"}
            continue
        assert event["state"] == "fresh"
        assert event["direction_mode"] == "four_sectors"
        assert event["sector"] == sector
        assert event["angle_deg"] == angle
        assert event["angle_convention"] == "robot_front_0_left_positive_ccw"
        assert event["trigger"] == "sound_activity"
        assert event["audio_window_start_us"] == EPOCH + (i - 12) * BLOCK_US
        assert event["audio_window_end_us"] == EPOCH + i * BLOCK_US
        assert event["timestamp_ms"] == event["audio_window_end_us"] // 1000
    quiet = np.zeros((doa.WINDOW, 6), dtype="<i2")
    assert stream(estimator, quiet, EPOCH + 36 * BLOCK_US) == [{"state": "no_event"}]


@pytest.mark.parametrize("spatial", [False, True])
@pytest.mark.parametrize("delays", [None, [0, 0], [2, 1]], ids=["silence", "common", "between_sectors"])
def test_no_direction_for_ambiguous_or_silent_audio(delays, spatial):
    pcm = np.zeros((36 * doa.WINDOW, 6), dtype="<i2") if delays is None else recording(delays)
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": spatial}, DEVICE, 6)
    assert stream(estimator, pcm) == [{"state": "no_event"}] * 36


@pytest.mark.parametrize("fault", ["dead", "copy", "clipped"])
def test_bad_microphone_after_valid_background(fault):
    pcm = recording(TEMPLATES["front"])
    sound = pcm[12 * doa.WINDOW:]
    sound[:, 2] = {"dead": 0, "copy": sound[:, 0], "clipped": -32768}[fault]
    assert stream(doa.Estimator(PROFILE, DEVICE, 6), pcm) == [{"state": "no_event"}] * 36


@pytest.mark.parametrize("change", [
    {"device": "hw:Other,0"}, {"channels": 4}, {"sample_rate": 48000},
    {"mic_channels": [1, 2, 2]}, {"mic_channels": [1, 2, 7]}, {"mic_channels": [1, 2, 3, 4]},
    {"mode": "unknown"}, {"templates": None}, {"spatial_whitening": "false"}, {"spatial_whitening": 1},
    {"templates": {name: xy for name, xy in TEMPLATES.items() if name != "left"}},
    *[{"templates": {**TEMPLATES, "left": xy}} for xy in (
        [2], [True, 2], [float("nan"), 2], [-13, 12], [0, 0], [2, .1],
    )],
])
def test_reject_invalid_or_indistinguishable_sector_calibration(change):
    with pytest.raises(ValueError):
        doa.Estimator({**PROFILE, **change}, DEVICE, 6)


@pytest.mark.parametrize("spatial", [False, True])
def test_gap_clears_pending_vote_and_restarts_background(spatial):
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": spatial}, DEVICE, 6)
    one_vote = recording(TEMPLATES["front"], active=6)
    assert stream(estimator, one_vote) == [{"state": "no_event"}] * 18
    after_gap = EPOCH + 20 * BLOCK_US
    events = stream(estimator, one_vote, after_gap)
    assert events == [{"state": "stale"}] + [{"state": "no_event"}] * 18
    confirmed = stream(estimator, one_vote[-6 * doa.WINDOW:], after_gap + 18 * BLOCK_US)
    assert confirmed[-1]["sector"] == "front"
    assert confirmed[-1]["audio_window_start_us"] == after_gap + 12 * BLOCK_US


def test_expired_votes_cannot_combine_across_long_background():
    one_vote = recording(TEMPLATES["right"], active=6)
    background = one_vote[:12 * doa.WINDOW]
    pcm = np.vstack((one_vote, background, background, one_vote[-6 * doa.WINDOW:]))
    assert stream(doa.Estimator(PROFILE, DEVICE, 6), pcm) == [{"state": "no_event"}] * 48


def test_detector_requires_matching_votes():
    detector = SectorDetector(TEMPLATES)
    left = recording(TEMPLATES["left"], active=6)[:, :3].reshape(-1, doa.WINDOW, 3)
    back = recording(TEMPLATES["back"], active=12)[:, :3].reshape(-1, doa.WINDOW, 3)
    assert all(detector.push(block) is None for block in left)
    # First back vote must replace the pending left vote.
    assert all(detector.push(block) is None for block in back[12:-1])
    assert detector.push(back[-1]) == ("back", 12)


def test_detector_resets_on_malformed_input():
    left = recording(TEMPLATES["left"], active=6)[:, :3].reshape(-1, doa.WINDOW, 3)
    for invalid in (np.full((doa.WINDOW, 3), np.nan), left[0, :-1]):
        detector = SectorDetector(TEMPLATES)
        assert all(detector.push(block) is None for block in left)
        with pytest.raises(ValueError):
            detector.push(invalid)
        # This vote would have completed a left event without the reset.
        assert all(detector.push(block) is None for block in left[-6:])


@pytest.mark.parametrize("spatial", [False, True])
def test_four_recordings_calibrate_and_classify_independent_audio(tmp_path, spatial):
    paths = {}
    for sector, delays in TEMPLATES.items():
        paths[sector] = tmp_path / (sector + ".wav")
        with wave.open(str(paths[sector]), "wb") as wav:
            wav.setparams((6, 2, doa.RATE, 0, "NONE", ""))
            wav.writeframes(recording(delays).tobytes())
    profile = calibrate(paths, DEVICE, [1, 2, 3], four_sectors=True, spatial_whitening=spatial)
    assert profile.get("spatial_whitening", False) is spatial
    assert profile["mode"] == "four_sectors"
    for sector, delays in TEMPLATES.items():
        np.testing.assert_allclose(profile["templates"][sector], delays, atol=.1)
        events = stream(doa.Estimator(profile, DEVICE, 6), recording(delays, seed=42))
        assert {e["sector"] for e in events if e["state"] == "fresh"} == {sector}
    with pytest.raises(ValueError):
        calibrate({**paths, "left": paths["front"]}, DEVICE, [1, 2, 3], four_sectors=True)
    for name, delays in TEMPLATES.items():
        pcm = recording(delays)
        pcm[:, 1] *= -1
        with wave.open(str(paths[name]), "wb") as wav:
            wav.setparams((6, 2, doa.RATE, 0, "NONE", ""))
            wav.writeframes(pcm.tobytes())
    with pytest.raises(ValueError, match="sector classifier"):
        calibrate(paths, DEVICE, [1, 2, 3], four_sectors=True, spatial_whitening=spatial)


@pytest.mark.parametrize("label", list(TEMPLATES))
def test_spatial_whitening_accepts_shorter_delays_but_rejects_overhead(label):
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": True}, DEVICE, 6)
    for factor in (0, .5, 1):
        estimator.reset()
        pcm = recording([int(delay * factor) for delay in TEMPLATES[label]])
        fresh = [e["sector"] for e in stream(estimator, pcm) if e["state"] == "fresh"]
        assert set(fresh) == ({label} if factor else set())


def test_whitening_requires_sectors_and_rejects_reversed_common_noise():
    with pytest.raises(ValueError, match="requires --four-sectors"):
        calibrate({}, DEVICE, [1, 2, 3], spatial_whitening=True)
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": True}, DEVICE, 6)
    pcm = recording([0, 0])
    pcm[:, 1] *= -1
    assert stream(estimator, pcm) == [{"state": "no_event"}] * 36


@pytest.mark.parametrize("gain", [[1, .7, -1], [1, -1, -.85], [1, -.8, 1]])
def test_whitened_inverted_zero_delay_with_modulated_gain(gain):
    rng = np.random.default_rng(0)
    pcm = rng.normal(0, 400, (125 * doa.WINDOW, 6))
    envelope = np.repeat([0, 1, .4, .7, .2, .8, 1, .25], doa.RATE)[:, None]
    pcm[:, :3] += rng.normal(0, 1400, (len(pcm), 1)) * envelope * gain
    estimator = doa.Estimator({**PROFILE, "spatial_whitening": True}, DEVICE, 6)
    assert stream(estimator, pcm.astype("<i2")) == [{"state": "no_event"}] * 125


@pytest.mark.parametrize("direction", list(TEMPLATES))
def test_spatial_consensus_uses_disjoint_windows(direction):
    from deep_robotics.s10_pro.sound_direction_sectors import _SpatialFilter

    k = list(TEMPLATES).index(direction)
    scores = np.zeros(16)
    scores[k] = .27
    scores[(k + 1) % 4] = .24
    def observation(mass, winner):
        return winner, mass, .27, .03, 3, True, mass * scores

    rows = [observation(m, k) for m in (140, 170, 50, 130)]
    assert _SpatialFilter.consensus(rows) == direction
    assert _SpatialFilter.consensus(rows[:3]) is None
    assert _SpatialFilter.consensus([rows[0]] * 4) is None
    rows[2] = observation(100, (k + 2) % 4)
    assert _SpatialFilter.consensus(rows) is None
    for rival in ((k + 2) % 4, 12, 13, 14, 15):
        scores[rival] = .26
        assert _SpatialFilter.consensus([observation(m, k) for m in (140, 170, 50, 130)]) is None
        scores[rival] = 0
