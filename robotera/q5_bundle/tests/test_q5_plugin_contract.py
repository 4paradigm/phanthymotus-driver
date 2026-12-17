"""Card/module loadability: the bundle only calls ``make_plugin``.

The PR review caught two silent failures that the behavioural tests could not
see: the host module had no factory, and the bus imported a helper that was
never shipped in this bundle. Import every new module here.
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path

import pytest

BUNDLE = Path(__file__).resolve().parents[1]
DRIVER = BUNDLE.parents[1]
for path in (BUNDLE, DRIVER):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

MODULES = (
    'teleop_host', 'teleop_child', 'teleop_rpc', 'teleop_bus', 'teleop_control',
    'arm_stream', 'motion_control', 'trajectory', 'trajectory_control',
    'playback_speed', 'ros_spin',
)


@pytest.mark.parametrize('name', MODULES)
def test_module_imports(name):
    importlib.import_module(name)


def test_host_exposes_the_bundle_factory():
    module = importlib.import_module('teleop_host')
    assert callable(getattr(module, 'make_plugin', None))
    assert getattr(module, 'CARD', None) == 'teleop_control'


def test_bus_helper_is_local_to_this_bundle():
    assert (BUNDLE / 'ros_spin.py').is_file()
