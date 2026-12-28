"""Package historical 5 cm A3 sweeps, reference poses and floor fits."""

import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def build(folder, target):
    history = json.loads((folder / "history.json").read_text())
    with (folder / "calibration.csv").open(encoding="utf-8-sig") as stream:
        fits = {r[0]: list(map(float, r[5:8])) for r in list(csv.reader(stream))[1:] if r[1] == "1"}
    data = dict(names=history["names"], bias=np.array([fits["415"], fits["457"]]) / 1000)
    for j, anchor in enumerate((290, -1)):
        q = np.asarray(history[str(j)])
        rotations = Rotation.from_quat(q[:, 31:35])
        yaw = rotations[anchor].as_euler("ZYX")[0]
        data[f"rotation{j}"] = (Rotation.from_euler("z", -yaw) * rotations[0]).as_matrix()
        data[f"pose{j}"] = q[0, :31]
        with np.load(folder / f"body{j}.npz") as body:
            data[f"root{j}"] = body["root"][0, 0]
            masks = np.concatenate([body["variants"], body["start"][None]])
            assert masks.shape == (8, 120, 120, 50)
            data[f"mask{j}"] = np.packbits(masks, axis=0)[0]
    np.savez_compressed(target, **data)


if __name__ == "__main__":
    build(Path(sys.argv[1]), Path(__file__).resolve().parents[1] / "resource/obstacle_monitor.npz")
