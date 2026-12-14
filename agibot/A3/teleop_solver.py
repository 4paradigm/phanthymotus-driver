"""A3 双臂逆运动学子进程。仅传递数值，不接触 ROS 或双臂控制权。"""

from __future__ import annotations

import math
import os
import socket
import subprocess
import sys
from pathlib import Path

from common import logsafe
from common.motion.worker import receive, send
from common.teleop_contract import MAX_INPUT_AGE_NS
from teleop_trajectory import MAX_JOINT_EXCURSION, TargetLimit, beyond_limit


def solve_arms(chains, targets, feedback, origin):
    joints = {}
    limit = None
    for side, chain in chains.items():
        try:
            joints[side] = chain.inverse(targets[side], feedback[side],
                                         origin=origin[side] if origin is not None else None)
        except TargetLimit as exc:
            # 仍检查另一侧。坏反馈、不可达等故障优先于可恢复的限位。
            if limit is None:
                limit = TargetLimit(str(exc), side=side, **exc.details)
    if limit is not None:
        raise limit
    return joints


class ArmIKProcess:
    """一个实时会话复用一个进程。只有求解线程可以等待请求，发令线程不访问套接字。"""

    def __init__(self, path, names, limits):
        self._config = {"path": str(path), "names": names, "limits": limits}
        self._process = self._socket = None

    def start(self):
        parent, child = socket.socketpair()
        self._socket = parent
        try:
            with child:
                # 小矩阵并行计算的调度开销较高，仅对子进程限制数值库线程数。
                env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
                self._process = subprocess.Popen(
                    [sys.executable, str(Path(__file__).resolve()), str(child.fileno())],
                    pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, env=env,
                )
            parent.settimeout(5.)
            send(parent, self._config)
            if receive(parent) != {"ready": True}:
                raise RuntimeError("ik_worker_start_failed")
            # 只限制进程通信阻塞。目标有效期由主进程按原始输入时间独立复核。
            parent.settimeout(MAX_INPUT_AGE_NS / 1e9)
        except (OSError, EOFError, ValueError, RuntimeError) as exc:
            self.close()
            raise RuntimeError("ik_worker_start_failed") from exc

    def close(self):
        sock, self._socket = self._socket, None
        if sock is not None:
            sock.close()
        process, self._process = self._process, None
        if process is not None:
            try:
                process.wait(timeout=0.25)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def restart(self):
        """丢弃失效通道和未完成请求。新进程只接收之后的新请求。"""
        self.close()
        self.start()

    def _decode_limit(self, result, origin):
        details = result["details"]
        if (origin is None or result.keys() != {"key", "error", "details"} or not isinstance(details, dict)
                or details.keys() != {"side", "joint_index", "excursion_rad", "max_excursion_rad"}):
            raise ValueError("invalid_arm_limit")
        side, index, offset = details["side"], details["joint_index"], details["excursion_rad"]
        names = self._config["names"][side]
        if (type(index) is not int or not 0 <= index < len(names)
                or type(offset) not in (float, int) or not math.isfinite(offset)
                or not beyond_limit(offset, MAX_JOINT_EXCURSION)
                or details["max_excursion_rad"] != MAX_JOINT_EXCURSION):
            raise ValueError("invalid_arm_limit")
        low, high = self._config["limits"][names[index]]
        start = origin[side][index]
        if beyond_limit(offset, max(high - start, start - low)):
            raise ValueError("invalid_arm_limit")
        return TargetLimit("joint_excursion_exceeded", **details)

    def solve(self, revision, sequence, targets, feedback, origin=None):
        if self._socket is None:
            raise RuntimeError("ik_worker_unavailable")
        key = [revision, sequence]
        poses = {side: [position.tolist(), rotation.tolist()]
                 for side, (position, rotation) in targets.items()}
        try:
            send(self._socket, {"key": key, "targets": poses, "feedback": feedback, "origin": origin})
            result = receive(self._socket)
            if result.get("key") != key:
                raise ValueError("ik_response_mismatch")
            if result.get("error") == "joint_excursion_exceeded":
                raise self._decode_limit(result, origin)
            if isinstance(result.get("error"), str):
                raise RuntimeError(result["error"])
            joints = result["joints"]
            if not isinstance(joints, dict) or joints.keys() != targets.keys():
                raise ValueError("invalid_arm_solution")
            for side, names in self._config["names"].items():
                values = joints[side]
                if not isinstance(values, list) or len(values) != len(names):
                    raise ValueError("invalid_arm_solution")
                for name, angle in zip(names, values):
                    lo, hi = self._config["limits"][name]
                    if type(angle) not in (float, int) or not math.isfinite(angle) or not lo <= angle <= hi:
                        raise ValueError("invalid_arm_solution")
            return joints
        except TargetLimit:
            raise
        except (OSError, EOFError, ValueError, KeyError, IndexError, TypeError, OverflowError) as exc:
            # 通信失效后不复用该通道，避免下一次接通收到上一次的解。
            self._socket.close()
            self._socket = None
            raise RuntimeError("ik_worker_failed") from exc


def _run(fd):
    logsafe.install(check_fd=False)
    import numpy as np

    from teleop_kinematics import DualArmKinematics

    with socket.socket(fileno=fd) as sock:
        config = receive(sock)
        model = DualArmKinematics(config["path"], config["names"], config["limits"])
        send(sock, {"ready": True})
        while True:
            try:
                request = receive(sock)
            except EOFError:
                return
            try:
                targets = {side: tuple(np.asarray(value) for value in pose)
                           for side, pose in request["targets"].items()}
                joints = solve_arms(model.chains, targets, request["feedback"], request.get("origin"))
                send(sock, {"key": request["key"], "joints": joints})
            except TargetLimit as exc:
                send(sock, {"key": request["key"], "error": str(exc), "details": exc.details})
            except (ValueError, ArithmeticError) as exc:
                send(sock, {"key": request["key"], "error": str(exc) or "arm_target_unavailable"})


if __name__ == "__main__":
    _run(int(sys.argv[1]))
