"""Release only freshly confirmed aligned workers in this service session."""

# =============================================================================
# 文件：franka/fr3/deploy/pnp-remote/release_follow.py
# 作用：只释放"本次服务会话内、刚被确认对齐"的 worker，避免误放其他进程占用的资源。
# 主要定义：release(record=False)
# 上游：pnp-card-ctl / run_*.py；下游：vendor_alignment.py 的状态文件。
# =============================================================================

import json
from pathlib import Path
import time


def release(record=False):
    root = Path(__file__).parent
    session = json.loads((root / "execution.json").read_text())
    selected = session.get("selected_arms", [])
    if not selected or any(side not in ("right", "left") for side in selected):
        raise RuntimeError("No aligned arm session exists")
    for side in selected:
        state = json.loads((root / f"execution-{side}.json").read_text())
        age = time.monotonic() - state["updated_monotonic"]
        if state.get("stage") != "vendor_aligned" or not 0 <= age <= 1:
            raise RuntimeError(f"{side} alignment is not freshly confirmed")
        if state.get("master_delta_rad", 1) > .05:
            raise RuntimeError(f"{side} master moved after alignment; align again")
    for side in selected:
        marker = root / f"record-{side}"
        if record:
            marker.touch()
        else:
            marker.unlink(missing_ok=True)
        (root / f"follow-gate-{side}").touch()


if __name__ == "__main__":
    import sys

    release(record=sys.argv[1:] == ["--record"])
