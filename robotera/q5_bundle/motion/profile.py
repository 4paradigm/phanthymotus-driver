"""Materialize only the live posture of a packaged, fixed-geometry Q5 profile."""
import json
import math
import tempfile
from pathlib import Path


def session_profile(path, feedback, now_ns):
    """Return (path, owned temporary directory), leaving custom profiles intact.

    Two kinds of locked joints exist on Q5: body joints that must be sampled
    from fresh feedback (legs, waist, neck) and joints that are simply parked
    (hands at 0 rad, wheels, suspension). The G1 profile only had the first
    kind, so this adds ``locked_joint_defaults`` without relaxing the freshness
    requirement for the sampled ones.
    """
    source = Path(path)
    profile = json.loads(source.read_text())
    if profile.get('runtime_baseline') != 'fresh_low_state':
        return str(source), None
    stamp = feedback.get('arm_ns')
    if type(stamp) is not int or not 0 <= now_ns - stamp <= 200_000_000:
        raise ValueError('arm_feedback_stale')
    names = profile['locked_joint_names']
    measured = feedback.get('locked_joints')
    if not isinstance(measured, dict) or set(measured) != set(names):
        raise ValueError('body_feedback_missing')
    if any(type(measured[n]) not in (int, float) or not math.isfinite(measured[n]) for n in names):
        raise ValueError('body_feedback_invalid')
    locked = {n: measured[n] for n in names}
    for name, value in (profile.get('locked_joint_defaults') or {}).items():
        if name in locked:
            raise ValueError('body_feedback_duplicate')
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('locked_default_invalid')
        locked[name] = value
    expected = set(names) | set(profile.get('locked_joint_defaults') or {})
    if set(locked) != expected:
        raise ValueError('locked_joint_mapping')
    profile['locked_joints'] = locked
    model = Path(profile['urdf_path'])
    profile['urdf_path'] = str(model if model.is_absolute() else (source.parent / model).resolve())
    profile['baseline_sample_ns'] = stamp
    directory = tempfile.TemporaryDirectory(prefix='q5-session-profile-')
    try:
        target = Path(directory.name) / 'profile.json'
        target.write_text(json.dumps(profile, sort_keys=True, separators=(',', ':')) + '\n')
        return str(target), directory
    except BaseException:
        directory.cleanup()
        raise
