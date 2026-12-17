"""The image must actually contain the teleop stack and its numerical deps.

The PR review's most expensive finding was a Dockerfile that copied every card
except the new ones. This test fails on the same mistake without building.
"""

from __future__ import annotations

import shlex
from pathlib import Path

BUNDLE = Path(__file__).resolve().parents[1]

NEW_MODULES = (
    'arm_stream.py', 'motion_control.py', 'teleop_control.py', 'teleop_bus.py',
    'teleop_host.py', 'teleop_child.py', 'teleop_rpc.py', 'trajectory.py',
    'trajectory_control.py', 'playback_speed.py', 'ros_spin.py',
)


def _copy_sources(text):
    sources = set()
    for line in text.splitlines():
        if not line.startswith('COPY '):
            continue
        parts = shlex.split(line)[1:]
        if parts and parts[-1].startswith('/'):
            parts = parts[:-1]
        sources.update(parts)
    return sources


def test_dockerfile_copies_every_teleop_module():
    text = (BUNDLE / 'Dockerfile').read_text(encoding='utf-8')
    sources = _copy_sources(text)
    missing = [name for name in NEW_MODULES if name not in sources]
    assert not missing, f'not copied into the image: {missing}'
    assert 'motion/' in sources
    assert (BUNDLE / 'motion' / 'q5_dual_arm.json').is_file()


def test_dockerfile_installs_the_verified_ik_stack():
    text = (BUNDLE / 'Dockerfile').read_text(encoding='utf-8')
    requirements = (BUNDLE / 'requirements.txt').read_text(encoding='utf-8')
    for token in ('numpy==2.2.6', 'scipy==1.15.3', 'casadi==3.8.1',
                  'libpinocchio==4.1.0'):
        assert token in requirements, token
    assert 'PIN_WHEEL_URL' in text and 'PIN_WHEEL_SHA256' in text
    assert 'from pinocchio import casadi' in text
