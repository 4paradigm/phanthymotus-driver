"""Serve the original PhanthyMotus loco card against a local Adam Pro simulation."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from http.server import ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import urllib.error
import urllib.request
from unittest.mock import patch

from prepare import VENDOR, DRIVER_ROOT

PORT = 18722


def call(port, method, params=None):
    request = urllib.request.Request(f'http://127.0.0.1:{port}/mcp',
        data=json.dumps({'jsonrpc': '2.0', 'id': 1, 'method': method, 'params': params or {}}).encode(),
        headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=6) as reply:
        rpc = json.load(reply)
    if 'error' in rpc:
        raise RuntimeError(rpc['error'])
    return rpc['result']


def action(port, name, **params):
    result = call(port, 'tools/call', {'name': 'loco', 'arguments': {'action': name, **params}})
    return json.loads(result['content'][0]['text'])


class SimRPC:
    """Subset of pnd.robot.RobotControl used by the card, with a local walking state."""
    def __init__(self, pb):
        self.pb = pb
        self.events = deque(maxlen=256)
        self.command = (0., 0., 0.)
        self.state = 'STAND_WALK'
        self.body_velocity = (0., 0., 0.)
        self.height = 0.0
        self.reject_next_zero = False
        self.lock = threading.Lock()

    def SetControlMode(self, request, context):
        return self.pb.SetControlModeResponse(success=request.domain_id == 1)

    def GetControlState(self, request, context):
        return self.pb.GetControlStateResponse(success=True, domain_id=1)

    def GetRobotState(self, request, context):
        with self.lock:
            x, y, w = self.body_velocity
            return self.pb.GetRobotStateResponse(success=True, fsm_state=self.state, vx=x, vy=y, vyaw=w,
                height=self.height, switchable_states=[], available_actions=['SetVelocity'] if self.state == 'STAND_WALK' else [])

    def SetMode(self, request, context):
        return self.pb.SetModeResponse(success=request.target_state == self.state, current_state=self.state)

    def SetHeight(self, request, context):
        return self.pb.SetHeightResponse(success=False, message='This velocity policy has no height target.')

    def SetVelocity(self, request, context):
        target = (request.vx, request.vy, request.vyaw)
        with self.lock:
            if self.state != 'STAND_WALK' and any(target):
                return self.pb.SetVelocityResponse(success=False, message='Reset the fallen simulation.')
            if self.reject_next_zero and not any(target):
                self.reject_next_zero = False
                return self.pb.SetVelocityResponse(success=False, message='Injected local stop rejection.')
            self.command = target
            self.events.append((time.monotonic(), target))
        return self.pb.SetVelocityResponse(success=True, message='Accepted by local MuJoCo controller.')


@contextmanager
def local_driver(port, canvas=False):
    import grpc
    driver = DRIVER_ROOT
    if not (driver / 'pndbotics/adam/device.py').exists():
        raise SystemExit('Run python prepare.py first.')
    sys.path[:0] = [str(driver), str(driver / 'pndbotics/adam')]
    import device
    import main as adam_server
    from grpc_client import AdamGrpcClient, pb2, pb2_grpc

    # Register exactly the methods the simulation models. Other RPCs use UNIMPLEMENTED.
    class Controller(SimRPC, pb2_grpc.RobotControlServicer):
        pass

    backend = Controller(pb2)
    completions = {}
    with ExitStack() as stack:
        pool = stack.enter_context(ThreadPoolExecutor(max_workers=4))
        server = grpc.server(pool)
        pb2_grpc.add_RobotControlServicer_to_server(backend, server)
        local_port = server.add_insecure_port('127.0.0.1:0')
        server.start()
        stack.callback(lambda: server.stop(0).wait())
        client = AdamGrpcClient('127.0.0.1', local_port)
        client.connect()
        stack.callback(client.close)
        plugins = {k: {'enabled': False} for k in ('state', 'estop', 'hand', 'hand_state', 'arm', 'model')}
        plugins['loco'] = {'enabled': True}
        bundle = device.AdamDeviceBundle({'variant': 'pro', 'plugins': plugins}, 'adam_pro_sim', None, client)
        adam_server._bundle = bundle
        if canvas:
            os.environ['AGENT_CORE_URL'] = 'https://127.0.0.1:15678'
        else:
            def completed(action_id, status, result, tool):
                completions[action_id] = (status, result)
            stack.enter_context(patch.object(device, '_notify_action_completion', completed))
        bundle.start_all()
        stack.callback(bundle.close_all)
        http = ThreadingHTTPServer(('127.0.0.1', port), adam_server.make_handler())
        stack.callback(http.server_close)
        worker = threading.Thread(target=http.serve_forever, kwargs={'poll_interval': 0.05}, daemon=True)
        worker.start()
        stack.callback(worker.join)
        stack.callback(http.shutdown)
        if canvas:
            adam_server._start_registration(http.server_port, 'Adam Pro MuJoCo', 'driver')
        yield http.server_port, backend, completions


def physics(raw=False, baseline=False):
    if not (VENDOR / 'model/pnd_robots/adam_pro/scene.xml').is_file():
        raise SystemExit('Missing Pro assets. Run python prepare.py first.')
    from physics import ProSimulation
    return ProSimulation(VENDOR / 'model', VENDOR / 'policy', raw=raw, baseline=baseline)


def step(sim, backend):
    with backend.lock:
        target = backend.command
    sim.step(target)
    with backend.lock:
        backend.body_velocity = tuple(sim.measured)
        backend.height = float(sim.data.qpos[2])
        if not sim.upright():
            backend.state = 'FALLEN'
            backend.command = (0., 0., 0.)


def serve(args):
    sim = physics(args.raw)
    with local_driver(args.port, args.canvas) as (port, backend, _), ExitStack() as stack:
        view = None
        if args.viewer:
            import mujoco.viewer
            view = stack.enter_context(mujoco.viewer.launch_passive(sim.model, sim.data))
            view.cam.distance = 3.2
            view.cam.elevation = -12
            view.cam.azimuth = 135
        print(f'SIM READY   http://127.0.0.1:{port}/mcp', flush=True)
        deadline = time.monotonic()
        while view is None or view.is_running():
            step(sim, backend)
            if view:
                view.cam.lookat[:] = sim.data.qpos[:3]
                view.sync()
            if not sim.upright():
                print(f'FAIL   Stand stability at t={sim.data.time:.2f} s. Stopping this simulation.', flush=True)
                return 1
            if round(sim.data.time / sim.dt) % 50 == 0:
                x, y, z, yaw = sim.pose()
                print(f't={sim.data.time:.1f} x={x:+.3f} m  y={y:+.3f} m  z={z:.3f} m  yaw={math.degrees(yaw):+.1f} deg', flush=True)
            deadline += sim.dt
            time.sleep(max(0., deadline - time.monotonic()))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='job', required=True)
    live = commands.add_parser('serve')
    live.add_argument('--viewer', action='store_true')
    live.add_argument('--raw', action='store_true', help='Run the original Pro policy targets without the lab tracking and filter.')
    live.add_argument('--canvas', action='store_true', help='Register with a test Agent Core sharing this host network at localhost:15678.')
    check = commands.add_parser('check')
    check.add_argument('--baseline', action='store_true', help='Score the previous velocity-policy stop against the same 5 cm limit.')
    check.add_argument('--json', metavar='FILE', help='Write the measurements to this file.')
    move = commands.add_parser('move')
    for key in ('vx', 'vy', 'vyaw'):
        move.add_argument('--' + key, type=float, default=0.)
    move.add_argument('--duration', type=float, required=True)
    stop = commands.add_parser('stop')
    ls = commands.add_parser('list')
    for sub in (live, move, stop, ls):
        sub.add_argument('--port', type=int, default=PORT)
    args = parser.parse_args()
    if args.job == 'serve':
        return serve(args)
    if args.job == 'check':
        from verify import verify
        return verify(args.json, baseline=args.baseline)
    if args.job == 'move':
        result = action(args.port, 'move', vx=args.vx, vy=args.vy, vyaw=args.vyaw, duration_s=args.duration)
    elif args.job == 'stop':
        result = action(args.port, 'stop')
    else:
        result = call(args.port, 'tools/list')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return int(result.get('success') is False)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
    except urllib.error.URLError as exc:
        raise SystemExit(f"MCP connection failed ({exc.reason}). Start lab.py serve and wait for SIM READY.")
