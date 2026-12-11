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
STATIC_UNIT = 'panther-static-localization.service'
MAPPING_UNIT = 'panther-mapping-slam.service'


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


def is_active(unit):
    result = subprocess.run(
        ['systemctl', 'is-active', '--quiet', unit],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return result.returncode == 0


def write_state(**payload):
    STATE_FILE.write_text(
        json.dumps(payload, ensure_ascii=True) + '\n',
        encoding='utf-8',
    )


def current_map_name():
    try:
        path = Path(MAP_PATH_FILE.read_text(encoding='utf-8').strip())
    except OSError:
        return None
    return path.parent.name if path.name else None


def switch_to_mapping():
    with LOCK:
        static_was_active = is_active(STATIC_UNIT)
        previous_map = current_map_name() if static_was_active else None
        try:
            if static_was_active:
                systemctl('stop', STATIC_UNIT)
            systemctl('start', MAPPING_UNIT)
            wait_active(MAPPING_UNIT)
        except Exception as exc:
            rollback_error = ''
            try:
                systemctl('stop', MAPPING_UNIT)
                if static_was_active:
                    systemctl('restart', STATIC_UNIT)
                    wait_active(STATIC_UNIT)
                    if previous_map:
                        write_state(mode='static', map_name=previous_map)
                    else:
                        write_state(mode='static')
                else:
                    systemctl('stop', STATIC_UNIT)
                    write_state(mode='idle')
            except Exception as rollback_exc:
                rollback_error = str(rollback_exc)
            if rollback_error:
                raise RuntimeError(
                    f'mapping switch failed: {exc}; rollback failed: '
                    f'{rollback_error}') from exc
            raise RuntimeError(
                f'mapping switch failed: {exc}; previous mode restored') from exc
        write_state(mode='mapping')
        return {'state': 'mapping'}


def switch_to_static(map_name):
    if not map_name or any(ch not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-' for ch in map_name):
        raise ValueError('invalid map name')
    yaml_path = MAPS_DIR / map_name / f'{map_name}.yaml'
    if not yaml_path.is_file():
        raise ValueError(f'map yaml not found: {yaml_path}')
    with LOCK:
        mapping_was_active = is_active(MAPPING_UNIT)
        static_was_active = is_active(STATIC_UNIT)
        previous_path = None
        try:
            previous_path = MAP_PATH_FILE.read_text(encoding='utf-8').strip()
        except OSError:
            pass
        previous_map = Path(previous_path).parent.name if previous_path else None
        try:
            if mapping_was_active:
                systemctl('stop', MAPPING_UNIT)
            MAP_PATH_FILE.write_text(str(yaml_path) + '\n', encoding='utf-8')
            systemctl('restart', STATIC_UNIT)
            wait_active(STATIC_UNIT)
        except Exception as exc:
            rollback_error = ''
            try:
                if mapping_was_active:
                    systemctl('stop', STATIC_UNIT)
                    if previous_path:
                        MAP_PATH_FILE.write_text(
                            previous_path + '\n', encoding='utf-8')
                    else:
                        try:
                            MAP_PATH_FILE.unlink()
                        except FileNotFoundError:
                            pass
                    systemctl('start', MAPPING_UNIT)
                    wait_active(MAPPING_UNIT)
                    write_state(mode='mapping')
                elif static_was_active and previous_path:
                    MAP_PATH_FILE.write_text(
                        previous_path + '\n', encoding='utf-8')
                    systemctl('restart', STATIC_UNIT)
                    wait_active(STATIC_UNIT)
                    write_state(mode='static', map_name=previous_map)
                else:
                    systemctl('stop', MAPPING_UNIT)
                    systemctl('stop', STATIC_UNIT)
                    if previous_path:
                        MAP_PATH_FILE.write_text(
                            previous_path + '\n', encoding='utf-8')
                    else:
                        try:
                            MAP_PATH_FILE.unlink()
                        except FileNotFoundError:
                            pass
                    write_state(mode='idle')
            except Exception as rollback_exc:
                rollback_error = str(rollback_exc)
            if rollback_error:
                raise RuntimeError(
                    f'static switch failed: {exc}; rollback failed: '
                    f'{rollback_error}') from exc
            raise RuntimeError(
                f'static switch failed: {exc}; previous mode restored') from exc
        write_state(mode='static', map_name=map_name)
        return {'state': 'static', 'map_name': map_name}


def switch_to_idle():
    with LOCK:
        systemctl('stop', MAPPING_UNIT)
        systemctl('stop', STATIC_UNIT)
        write_state(mode='idle')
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
                    'static': is_active(STATIC_UNIT),
                    'mapping': is_active(MAPPING_UNIT),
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
