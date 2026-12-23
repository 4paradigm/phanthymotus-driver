"""Local DDS test doubles for the Adam upper-body cards."""
import sys
from importlib.util import find_spec
from types import ModuleType, SimpleNamespace

# These tests do not exercise vision or require NumPy.
if "numpy" not in sys.modules and find_spec("numpy") is None:
    sys.modules["numpy"] = ModuleType("numpy")
    try:
        from device import ArmControlPlugin
    finally:
        del sys.modules["numpy"]
else:
    from device import ArmControlPlugin


class FakePublisher:
    def __init__(self):
        self.commands = []

    def Write(self, command, **kwargs):
        self.commands.append(command)


def fake_lowcmd(dof):
    return SimpleNamespace(
        mode_pr=0,
        motor_cmd=[
            SimpleNamespace(mode=0, q=0., dq=0., tau=0., kp=0., kd=0., ki=0.)
            for _ in range(dof)
        ],
    )


def prime_arm_plugin(publisher):
    plugin = ArmControlPlugin({}, "", None, dds_lowcmd_pub=publisher)
    with plugin.target_lock:
        plugin._seed_hold_locked([index / 100.0 for index in range(plugin._DOF)])
    plugin._state_ready.set()
    return plugin
