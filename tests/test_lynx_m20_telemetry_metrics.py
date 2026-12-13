"""Numerical and segment boundaries on decoded, synthetic M20 source frames."""

import importlib.util
import json
import math
from copy import deepcopy
from pathlib import Path

import pytest


DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
spec = importlib.util.spec_from_file_location("m20_metrics", DRIVER / "telemetry_metrics.py")
metrics = importlib.util.module_from_spec(spec)
spec.loader.exec_module(metrics)
TOOLS = {k: fn for group in metrics.METRICS.values() for k, (fn, _) in group.items()}


def read(name, *samples):
    history = {}
    results = []
    for sample in samples:
        original = deepcopy(sample)
        result = TOOLS[name](sample, history)
        assert sample == original
        assert result and json.loads(json.dumps(result, allow_nan=False)) == result
        results.append(result)
    return results[-1]


def header(ms, frame):
    return {"stamp": {"sec": ms // 1000, "nanosec": ms % 1000 * 1_000_000}, "frame_id": frame}


def joints(i=0):
    rows = [dict(data_id=k, status_word=1, position=0, velocity=0, torque=-k,
                 motion_temp=k + 20, driver_temp=k + 22) for k in range(16)]
    rows[2]["position"] = i
    return {"header": header(1000 + 20 * i, i), "data": {"joints_data": rows}}


def motion(i=0, *, state=1, gait=0, height=0, number=0):
    return {"header": header(1000 + 20 * i, number),
            "data": {"motion_state": {"state": state}, "gait_state": {"gait": gait}, "height": height}}


def imu(ms=1000, *, frame="", x=0, w=1, z=0):
    return {"header": header(ms, frame), "orientation": dict(x=0, y=0, z=z, w=w),
            "angular_velocity": dict(x=x, y=0, z=0), "linear_acceleration": dict(x=0, y=3, z=4),
            "orientation_covariance": [0] * 9, "angular_velocity_covariance": [0] * 9,
            "linear_acceleration_covariance": [0] * 9}


def test_incomplete_fields_do_not_hide_valid_zero_or_duplicate_ids():
    sample = joints()
    rows = sample["data"]["joints_data"]
    rows[15]["data_id"] = 0
    valid = read("joint_field_coverage", sample)
    assert valid["complete"] and valid["duplicate_count"] == 1
    assert valid["duplicates"] == [{"id": 0, "slots": [0, 15]}]
    del rows[2]["position"]
    rows[3]["data_id"] = -1
    rows[4]["status_word"] = 65536
    rows[5]["torque"] = True
    rows[6]["velocity"] = math.inf
    rows[7]["driver_temp"] = 4e38
    invalid = read("joint_field_coverage", sample)
    assert not invalid["complete"] and invalid["duplicates"] == valid["duplicates"]
    assert invalid["missing_slots"] == dict(data_id=[3], status_word=[4], position=[2],
                                            velocity=[6], torque=[5], motion_temp=[], driver_temp=[7])


@pytest.mark.parametrize("count", [0, 15, 17])
def test_fixed_sdk_slot_count(count):
    with pytest.raises(ValueError):
        read("joint_field_coverage", {"data": {"joints_data": [{}] * count}})


def test_thermal_sign_and_stable_torque_ties():
    sample = joints()
    rows = sample["data"]["joints_data"]
    rows[3]["driver_temp"] = 19
    report = read("joint_thermal_offsets", sample)
    assert report["median_raw"] == 27.5
    assert report["signed_residuals"] == [i - 7.5 for i in range(16)]
    assert report["driver_minus_motor"][3] == -4
    rows[6]["torque"] = 15
    ranking = read("joint_torque_rank", sample)
    assert ranking["top_slots"] == [6, 15, 14] and ranking["signed_torque_raw"] == [15, -15, -14]
    rows[1]["torque"] = math.nan
    with pytest.raises(ValueError):
        read("joint_torque_rank", sample)


def test_travel_expires_window_but_not_anchor_and_resets_on_layout_change():
    samples = [joints(i) for i in range(17)]
    travel = read("joint_travel_window", *samples)
    assert travel["window_samples"] == 16
    assert travel["range_raw"][2] == 15 and travel["delta_raw"][2] == 16
    samples[-1]["data"]["joints_data"][0]["data_id"] = 16
    fresh = read("joint_travel_window", *samples)
    assert fresh["window_samples"] == 1 and fresh["range_raw"] is fresh["delta_raw"] is None


def test_status_uses_low_bit_first_and_does_not_xor_a_new_layout():
    sample = joints(1)
    row = sample["data"]["joints_data"][4]
    row["status_word"] = 32768
    result = read("joint_status_bit_census", joints(), sample)
    assert result["counts_lsb_first"] == [15] + [0] * 14 + [1]
    assert result["changed_slots"] == [4] and result["xor_masks"][4] == 32769
    row["data_id"] = 65535
    assert read("joint_status_bit_census", joints(), sample)["xor_masks"] is None


def test_motion_dwell_uses_source_time_and_distinct_gaits():
    seq = [motion(0, gait=2**32 - 1), motion(2), motion(5, state=-1), motion(6, state=-1)]
    result = read("motion_state_dwell", *seq)
    assert result["previous_s"] == .1 and result["current_s"] == .02
    assert result["distinct_pairs"] == 3
    assert result["pairs"][0] == {"state": -1, "gait": 0, "count": 2}
    assert result["pairs"][-1]["gait"] == 2**32 - 1
    tail = read("motion_state_dwell", *seq, *(motion(i, state=-1) for i in range(7, 23)))
    assert tail["pairs"] == [{"state": -1, "gait": 0, "count": 16}]
    assert tail["current_s"] == .34


@pytest.mark.parametrize("args", [{"gait": -1}, {"gait": 2**32}, {"state": True}, {"state": 2**31}])
def test_motion_state_and_gait_have_different_sdk_ranges(args):
    with pytest.raises(ValueError):
        read("motion_state_dwell", motion(**args))


def test_height_and_dwell_do_not_use_zero_or_reversed_clocks():
    a, b = motion(height=.25), motion(1, height=.5)
    assert read("motion_height_baseline", a, b)["relative_height_raw"] == .25
    assert read("motion_height_baseline", a, b, a)["baseline_raw"] == .25
    zero = motion(-50, height=.5)
    untimed = read("motion_height_baseline", a, zero)
    assert untimed["height_raw"] == .5 and untimed["relative_height_raw"] is None
    assert read("motion_state_dwell", a, zero)["current_s"] is None
    assert read("motion_state_dwell", zero, b)["clock"] == "reset"


@pytest.mark.parametrize("old,new,status,gap", [
    (8, 11, "forward", 2), (0, 0, "duplicate", None), (21, 8, "reverse_or_reset", None),
    (2**64 - 1, 0, "wrapped", 0), (2**64 - 2, 1, "wrapped", 2),
    (0, 2**53 + 2, "forward", str(2**53 + 1)), (0, 2**63, "reverse_or_reset", None),
])
def test_unsigned_serial_arithmetic(old, new, status, gap):
    result = read("motion_counter_audit", motion(number=old), motion(1, number=new))
    assert result["frame_id"] == str(new)
    assert result["status"] == status and result["missing_numbers"] == gap


def test_no_counter_gap_claim_after_clock_restart():
    result = read("motion_counter_audit", motion(2, number=5), motion(0, number=11))
    assert result["status"] == "initial" and result["missing_numbers"] is None
    with pytest.raises(ValueError):
        read("motion_counter_audit", motion(number=2**64))


def test_imu_sentinel_unknown_covariance_and_bad_quaternion_norm():
    sample = imu(w=2)
    sample["angular_velocity_covariance"][0] = 1
    invalid = read("imu_estimate_coverage", sample)
    assert invalid["available_count"] == 2 and invalid["quaternion_norm"] == 2
    assert invalid["groups"]["orientation"] == "invalid_norm"
    sample["orientation_covariance"][0] = -1
    result = read("imu_estimate_coverage", sample)
    assert result["quaternion_norm"] is None and result["available_count"] == 2
    assert result["groups"] == dict(orientation="absent", linear_acceleration="unknown_covariance",
                                    angular_velocity="provided")
    with pytest.raises(ValueError):
        read("imu_pose_increment", sample)


def test_force_direction_requires_defined_acceleration():
    sample = imu()
    result = read("imu_force_direction", sample)
    assert result["direction"] == [0, .6, .8] and result["magnitude_m_s2"] == 5
    sample["linear_acceleration"] = dict(x=0, y=0, z=0)
    assert read("imu_force_direction", sample)["direction"] is None
    sample["linear_acceleration_covariance"][0] = -1
    with pytest.raises(ValueError):
        read("imu_force_direction", sample)


@pytest.mark.parametrize("bad", [[0] * 8, [False] * 9, [0] * 8 + [-1], [math.inf] * 9])
def test_malformed_covariance_does_not_imply_availability(bad):
    sample = imu()
    sample["angular_velocity_covariance"] = bad
    with pytest.raises(ValueError):
        read("imu_gyro_noise_budget", sample)


def test_jitter_uses_sixteen_intervals_and_integer_source_time():
    start = 1_700_000_000_000
    series = [imu(start), imu(start + 19), imu(start + 40)]
    assert read("imu_stamp_jitter", *series)["std_ms"] == 1
    series.extend(imu(start + 40 + i * 20) for i in range(1, 17))
    result = read("imu_stamp_jitter", *series)
    assert result["intervals"] == 16 and result["std_ms"] == 0


def test_gyro_centers_all_axes_and_uses_actual_dt():
    a, b = imu(x=1), imu(1020, x=-1)
    a["angular_velocity"].update(y=4, z=5)
    b["angular_velocity"].update(y=8, z=5)
    result = read("imu_gyro_noise_budget", a, b)
    assert result["rms_rad_s"] == pytest.approx(math.sqrt(5))
    assert result["rad_s2"] == [-100, 200, 0]
    assert read("imu_gyro_noise_budget", *[imu(1000 + i, x=i % 2) for i in range(20)])["window_samples"] == 16


def test_shortest_quaternion_angle_does_not_count_sign_as_motion():
    result = read("imu_pose_increment", imu(), imu(1020, w=-1))
    assert result["hemisphere_flip"] and result["angle_deg"] == 0
    assert read("imu_pose_increment", imu(), imu(1020, w=0, z=1))["angle_deg"] == 180
    turn = imu(1020, w=-math.sqrt(.5), z=-math.sqrt(.5))
    assert read("imu_pose_increment", imu(), turn)["angle_deg"] == pytest.approx(90)
    with pytest.raises(ValueError):
        read("imu_pose_increment", imu(w=0))


@pytest.mark.parametrize("last", [imu(0), imu(999), imu(1000), imu(1501), imu(1020, frame="other")])
def test_imu_breaks_clear_all_windows(last):
    assert read("imu_pose_increment", imu(), last)["angle_deg"] is None
    assert read("imu_stamp_jitter", imu(), last)["intervals"] == 0
    gyro = read("imu_gyro_noise_budget", imu(), last)
    assert gyro["rms_rad_s"] is gyro["rad_s2"] is None
