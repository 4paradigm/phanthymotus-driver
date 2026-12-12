"""A lost Core child must not leave a healthy-looking, silent Driver."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"))
from domain_bridge import CoreBridge


def test_dead_core_child_uses_driver_shutdown_signal():
    bridge=object.__new__(CoreBridge)
    bridge._stop=Mock()
    bridge._stop.wait.return_value=False
    bridge._worker=Mock()
    bridge._worker.is_alive.return_value=False
    with patch("domain_bridge.os.kill") as kill,patch("domain_bridge.os.getpid",return_value=123):
        bridge._monitor_worker()
    import signal
    kill.assert_called_once_with(123,signal.SIGTERM)


def test_normal_bridge_shutdown_does_not_signal_parent():
    bridge=object.__new__(CoreBridge)
    bridge._stop=Mock()
    bridge._stop.wait.return_value=True
    bridge._worker=Mock()
    with patch("domain_bridge.os.kill") as kill:
        bridge._monitor_worker()
    kill.assert_not_called()
