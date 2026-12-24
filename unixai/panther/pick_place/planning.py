"""Runs ``transfer.plan`` and ``transfer.plan_place`` in their own process.

Planning is thousands of small numpy calls, and each one hands Python's
interpreter lock to the driver's camera, bridge and ROS threads: 0.13 s of work
took 2.9 s next to one busy thread and over 10 s inside the driver on the robot
(2026-12-23), with the arm standing still.
"""

from __future__ import annotations

import os
import pickle
import subprocess
import sys
from pathlib import Path

from .transfer import plan, plan_place

PLAN_TIMEOUT_S = 30.0


def plan_apart(*args, **kwargs):
    """``transfer.plan`` with the same arguments, result and exceptions."""
    return _apart(plan, args, kwargs)


def plan_place_apart(*args, **kwargs):
    """``transfer.plan_place`` with the same arguments, result and exceptions."""
    return _apart(plan_place, args, kwargs)


def _apart(work, args, kwargs):
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join(path for path in sys.path if path),
                       OPENBLAS_NUM_THREADS="1")
    finished = subprocess.run([sys.executable, "-m", "pick_place.planning"], input=pickle.dumps((work, args, kwargs)),
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=environment,
                              cwd=Path(__file__).resolve().parents[1], timeout=PLAN_TIMEOUT_S)
    if finished.returncode:
        raise RuntimeError("Planning process failed: " + finished.stderr.decode(errors="replace")[-300:])
    planned, error = pickle.loads(finished.stdout)
    if error is not None:
        raise error
    return planned


def main():
    # Only the answer may reach the pipe.
    answer, sys.stdout = sys.stdout.buffer, sys.stderr
    work, args, kwargs = pickle.load(sys.stdin.buffer)
    try:
        reply = (work(*args, **kwargs), None)
    except Exception as exc:
        reply = (None, exc)
    answer.write(pickle.dumps(reply))


if __name__ == "__main__":
    main()
