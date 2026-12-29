"""Serve the onboard ISP JPEG stream to the Orin on the robot's wired link."""

import argparse
import select
import signal
import socket
import subprocess
import sys
import time
from ipaddress import IPv4Address
from pathlib import Path

import yaml

from common import logsafe

from .camera_isp import (
    CLOCK_PROBE, MAX_HANDSHAKE_NS, check_isp_device, isp_command, isp_settings, isp_tcp_address, stop_capture,
)

# Allow a stale client to disconnect even after the driver's clock deadline.
DISCONNECT_GRACE_S = 0.05


def clock_sample():
    return f"Q1CLK1:{time.monotonic_ns():016x}\n".encode("ascii")


def answer_clock_probe(listener, peer_ip, hello):
    # The ISP owns the JPEG socket. Echo its session prefix on a short
    # connection so a new capture cannot provide the old stream's clock.
    try:
        # select() readiness can disappear if the queued peer resets.
        listener.setblocking(False)
        try:
            probe, peer = listener.accept()
        except BlockingIOError:
            return
        finally:
            listener.setblocking(True)
        with probe:
            if peer[0] == peer_ip:
                # A newly accepted connection may not have its marker yet.
                probe.settimeout(MAX_HANDSHAKE_NS / 1e9)
                if probe.recv(1) == CLOCK_PROBE:
                    probe.sendall(hello + clock_sample())
    except OSError as exc:
        print(f"Camera relay clock probe failed: {exc}", file=sys.stderr)


def serve(address, peer_ip, command):
    with socket.create_server(address, backlog=1) as listener:
        while True:
            stream, client = listener.accept()
            with stream:
                if client[0] != peer_ip:
                    continue
                try:
                    # An idle camera must still release a client whose wired link disappears.
                    stream.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                    stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 4)
                    stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 1)
                    stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)
                    stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, 4000)
                    # Sample before opening the ISP. Legacy JPEG readers skip this prefix.
                    hello = clock_sample()
                    stream.sendall(hello)
                    # A late probe for the previous capture closes on seeing a new hello.
                    # Let it disconnect before acquiring the ISP for a new stream.
                    readable, _, _ = select.select([stream], [], [], DISCONNECT_GRACE_S)
                    if readable:
                        continue
                    capture = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream)
                    try:
                        while capture.poll() is None:
                            readable, _, _ = select.select([stream, listener], [], [], 0.2)
                            if stream in readable:
                                # The receiver only reads. An incoming event ends this capture.
                                break
                            if listener in readable:
                                answer_clock_probe(listener, peer_ip, hello)
                    finally:
                        stop_capture(capture)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    print(f"Camera relay: {exc}", file=sys.stderr)


def stop_relay(_signum, _frame):
    raise SystemExit(0)


def main():
    logsafe.install()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen", required=True, type=isp_tcp_address)
    parser.add_argument("--peer", required=True, type=IPv4Address)
    parser.add_argument("--device", required=True)
    args = parser.parse_args()

    check_isp_device(args.device)
    config = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text(encoding="utf-8"))["camera_rgb"]
    fps, quality, width = isp_settings(config, connected=True, captures=True)
    command = isp_command(args.device, fps, quality, width)
    signal.signal(signal.SIGTERM, stop_relay)
    serve(args.listen, str(args.peer), command)


if __name__ == "__main__":
    main()
