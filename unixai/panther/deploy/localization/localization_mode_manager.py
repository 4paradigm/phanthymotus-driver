#!/usr/bin/env python3
import json
import os
from pathlib import Path
import socketserver
import subprocess
import threading
import time


CONTROL_DIR = Path('/opt/phanthy-motus/data/localization_control')
SOCKET_PATH = CONTROL_DIR / 'control.sock'
MAPS_DIR = Path('/opt/phanthy-motus/data/maps')
MAP_PATH_FILE = Path('/home/unix_ai/config/static_map.path')
STATE_FILE = CONTROL_DIR / 'state.json'
LOCK = threading.Lock()


def systemctl(*args):
    subprocess.run(
        ['systemctl', *args],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )


def wait_active(unit, timeout_s=20):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        result = subprocess.run(
            ['systemctl', 'is-active', '--quiet', unit],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if result.returncode == 0:
            return
        time.sleep(0.5)
    raise RuntimeError(f'{unit} did not become active within {timeout_s}s')


def switch_to_mapping():
    with LOCK:
        systemctl('stop', 'panther-static-localization.service')
        systemctl('start', 'panther-mapping-slam.service')
        wait_active('panther-mapping-slam.service')
        STATE_FILE.write_text(
            json.dumps({'mode': 'mapping'}, ensure_ascii=True) + '\n',
            encoding='utf-8',
        )
        return {'state': 'mapping'}


def switch_to_static(map_name):
    if not map_name or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-' for ch in map_name):
        raise ValueError('invalid map name')
    yaml_path = MAPS_DIR / map_name / f'{map_name}.yaml'
    if not yaml_path.is_file():
        raise ValueError(f'map yaml not found: {yaml_path}')
    with LOCK:
        systemctl('stop', 'panther-mapping-slam.service')
        MAP_PATH_FILE.write_text(str(yaml_path) + '\n', encoding='utf-8')
        systemctl('restart', 'panther-static-localization.service')
        wait_active('panther-static-localization.service')
        STATE_FILE.write_text(
            json.dumps({'mode': 'static', 'map_name': map_name}, ensure_ascii=True) + '\n',
            encoding='utf-8',
        )
        return {'state': 'static', 'map_name': map_name}


def switch_to_idle():
    with LOCK:
        systemctl('stop', 'panther-mapping-slam.service')
        systemctl('stop', 'panther-static-localization.service')
        STATE_FILE.write_text(
            json.dumps({'mode': 'idle'}, ensure_ascii=True) + '\n',
            encoding='utf-8',
        )
        return {'state': 'idle'}


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            request = json.loads(self.rfile.readline().decode('utf-8'))
            action = request.get('action')
            if action == 'mapping':
                result = switch_to_mapping()
            elif action == 'static':
                result = switch_to_static(str(request.get('map_name', '')))
            elif action == 'idle':
                result = switch_to_idle()
            elif action == 'status':
                result = {
                    'state': 'status',
                    'static': subprocess.run(
                        ['systemctl', 'is-active', '--quiet',
                         'panther-static-localization.service']
                    ).returncode == 0,
                    'mapping': subprocess.run(
                        ['systemctl', 'is-active', '--quiet',
                         'panther-mapping-slam.service']
                    ).returncode == 0,
                }
            else:
                raise ValueError(f'unknown action: {action}')
            response = {'ok': True, **result}
        except Exception as exc:
            response = {'ok': False, 'error': str(exc)}
        self.wfile.write(
            (json.dumps(response, ensure_ascii=True) + '\n').encode('utf-8')
        )


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True


def main():
    CONTROL_DIR.mkdir(parents=True, exist_ok=True)
    try:
        SOCKET_PATH.unlink()
    except FileNotFoundError:
        pass
    with Server(str(SOCKET_PATH), Handler) as server:
        os.chmod(SOCKET_PATH, 0o660)
        server.serve_forever()


if __name__ == '__main__':
    main()
