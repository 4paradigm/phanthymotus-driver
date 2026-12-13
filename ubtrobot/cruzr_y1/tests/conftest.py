"""Put this component and the repo root on sys.path for the Y1 suite.

These tests cannot live in the repo-root ``tests/`` directory: the component's
modules are named ``device``, ``camera``, ``cards`` and so on, and the root run
flattens every driver's directory onto one ``sys.path`` — ``tests/
test_s10_monitor_runtime.py`` already imports a bare ``device``, so a second
one would shadow it depending on collection order.

Without this file the suite only ran as
``cd ubtrobot/cruzr_y1 && PYTHONPATH=<repo root> python3 -m pytest tests``,
and the undocumented ``PYTHONPATH`` is what made it look broken. With it the
command is just ``python3 -m pytest ubtrobot/cruzr_y1/tests`` from anywhere.

Give this suite its own pytest process, the way ``phanthymotus`` keeps
``perception/tests`` and ``actucore/tests`` apart. Collecting it in the same
run as the root ``tests/`` directory makes ``test_mcp_binding``'s ``import
main`` resolve to whichever driver's ``main.py`` was imported first.
"""
import sys
from pathlib import Path

_COMPONENT = Path(__file__).resolve().parent.parent
_REPO_ROOT = _COMPONENT.parent.parent

for _path in (_REPO_ROOT, _COMPONENT):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

# test_camera spawns `python -c` subprocesses that import `device`, which
# imports `common`. A subprocess inherits the environment, not our sys.path,
# so publish the same two entries through PYTHONPATH as well.
import os

_existing = os.environ.get('PYTHONPATH', '')
_wanted = [p for p in (str(_COMPONENT), str(_REPO_ROOT))
           if p not in _existing.split(os.pathsep)]
if _wanted:
    os.environ['PYTHONPATH'] = os.pathsep.join(_wanted + ([_existing] if _existing else []))
