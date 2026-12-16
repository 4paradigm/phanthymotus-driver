"""Subprocess-only fault fixture. Not included in the driver runtime image."""
import os
from pathlib import Path
import signal
import socket
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from common.motion.worker import receive, send
from agibot.A3.teleop_kinematics import MODEL_SHA256


def main():
    mode = sys.argv[1]
    with socket.socket(fileno=int(sys.argv[2])) as channel:
        if mode == "startup_hang":
            time.sleep(30)
            return
        if mode == "hang":
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        send(channel, {"ready": True, "model_sha256": "0"*64 if mode == "wrong_model" else MODEL_SHA256})
        request = receive(channel)
        if mode == "exit":
            os._exit(19)
        if mode == "hang":
            time.sleep(30)
            return
        if mode == "identity":
            send(channel, {"identity": {"request": -1}})
        elif mode == "oversized":
            channel.sendall((3*1024*1024).to_bytes(4, "big"))
        elif mode == "bad_result":
            send(channel, {"identity": request["identity"], "result": {"accepted": True}})
        elif mode == "fragment":
            # Keep each individual read below the timeout, but exceed the
            # absolute request deadline. The parent must not extend the budget.
            for byte in (100).to_bytes(4, "big"):
                channel.sendall(bytes([byte]))
                time.sleep(.025)


if __name__ == "__main__":
    try:
        main()
    except (EOFError, OSError):
        pass
