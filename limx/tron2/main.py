#!/usr/bin/env python3
"""TRON2 sensors and guarded arm, head, gripper and preset motion control."""
from pathlib import Path
import sys


def common_root(entry):
    directory = Path(entry).resolve().parent
    for candidate in (directory, *directory.parents):
        if (candidate / 'common' / 'logsafe.py').is_file():
            return candidate
    raise ImportError('Missing common/logsafe.py in image or repository')


sys.path.insert(0, str(common_root(__file__)))
from common import logsafe
logsafe.install()

import asyncio
import logging
import math
import os
import re
import signal
import ssl
from urllib.parse import urlparse

import aiohttp
from aiohttp import web
import yaml


def load_settings():
    from camera import CAMERA_SOURCES
    from depth_camera import DEPTH_CAMERA_SOURCES
    from bridge_client import resolve_bridge_config
    path = Path(os.environ.get('CONFIG_PATH', Path(__file__).with_name('config.yaml')))
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get('mcp_port') != 15791:
        raise ValueError('Expected MCP port 15791')
    robot = config.get('robot', {})
    if not isinstance(robot, dict):
        raise ValueError('Expected robot configuration')
    serial = os.environ.get('TRON2_SERIAL') or robot.get('serial', '')
    if not isinstance(serial, str) or (serial and not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', serial)):
        raise ValueError('Invalid TRON2_SERIAL')
    url = os.environ.get('TRON2_ROBOT_URL') or robot.get('url', '')
    if not isinstance(url, str):
        raise ValueError('Expected vendor WebSocket URL')
    parsed = urlparse(url)
    if parsed.scheme not in ('ws', 'wss') or not parsed.hostname or parsed.port != 5000 \
            or parsed.username or parsed.password or parsed.query or parsed.fragment \
            or parsed.path not in ('', '/'):
        raise ValueError('Configure vendor WebSocket on port 5000')
    settings = {'serial': serial, 'url': url}
    for name, default, low, high in (
            ('poll_interval_seconds', .5, .1, 5),
            ('response_timeout_seconds', 5, 1, 10),
            ('stale_after_seconds', 5, 1, 30)):
        value = robot.get(name, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid ' + name)
        settings[name] = value
    if settings['stale_after_seconds'] < settings['poll_interval_seconds']:
        raise ValueError('Stale threshold must cover the poll interval')
    plugins = config.get('plugins', {})
    allowed = ({'action_states', 'eef', 'vision_capture', 'loco_servo_arm', 'loco_leg', 'battery','joints','joint_state', 'arm_control', 'move_head', 'pose', 'gripper', 'gripper_left', 'gripper_right','head_visual_follow'}
               | set(CAMERA_SOURCES) | set(DEPTH_CAMERA_SOURCES))
    if not isinstance(plugins, dict) or set(plugins) - allowed:
        raise ValueError('Only TRON2 sensor, arm_control and gripper plugins may be configured')
    enabled = []
    for name, value in plugins.items():
        if not isinstance(value, dict) or type(value.get('enabled')) is not bool:
            raise ValueError('Expected boolean enabled for ' + name)
        if value['enabled']:
            enabled.append(name)
    if not set(enabled) & ({'action_states', 'joints','battery','joint_state','eef','vision_capture'} | set(CAMERA_SOURCES) | set(DEPTH_CAMERA_SOURCES)):
        raise ValueError('Enable at least one read-only sensor')
    if 'head_visual_follow' in enabled and (not {'camera','move_head'} <= set(enabled) or not {'joint_state','joints'} & set(enabled)):
        raise ValueError('头部跟随需要joint_state、camera和move_head')
    settings['loco_servo_arm'] = plugins.get('loco_servo_arm', {})
    settings['enabled_cards'] = enabled
    settings['home_file'] = os.environ.get('TRON2_HOME_FILE', '/config/tron2/home.json')
    if 'bridge' in config or os.environ.get('TRON2_BRIDGE_HOST') or os.environ.get('TRON2_BRIDGE_PORT') or (
            set(enabled) & (set(DEPTH_CAMERA_SOURCES) | {'action_states'})):
        b_host, b_port, b_enabled = resolve_bridge_config(config.get('bridge'))
        settings['bridge'] = {'host': b_host, 'port': b_port, 'enabled': b_enabled}
    # Fixed read-only video source on the same configured robot host. Callers
    # cannot select arbitrary URLs, topics, credentials, or control endpoints.
    host = '[' + parsed.hostname + ']' if ':' in parsed.hostname else parsed.hostname
    settings['camera_urls'] = {name: 'http://' + host + ':59001/stream?topic=' + source[1] + '&quality=80&rotate=0'
                               for name, source in CAMERA_SOURCES.items()}
    settings['camera_url'] = settings['camera_urls']['camera']
    return settings


async def identify_configuration(reader):
    """Wait for the first vendor feedback; reader owns later reconnection identity."""
    from state import configuration
    if reader.configuration['state'] != 'pending':
        return
    while reader.info_at is None:
        await asyncio.sleep(.05)
    if reader.configuration.get('state') == 'pending':
        reader.configuration = configuration(reader.serial)
    logging.getLogger('tron2').info('Startup configuration: %s (%s)',
        reader.configuration['mode'], reader.configuration['state'])


async def run():
    from device import Adapter, SENSOR_TOPICS, PORT, LOG
    from ros2 import JsonPublisher
    from camera import CAMERA_SOURCES
    from depth_camera import DEPTH_CAMERA_SOURCES
    from action_states import ACTION_STATE_TOPICS
    settings = load_settings()
    publisher = JsonPublisher(
        [SENSOR_TOPICS[name] for name in settings['enabled_cards'] if name in SENSOR_TOPICS],
        image_topics=[source[0] for name, source in CAMERA_SOURCES.items() if name in settings['enabled_cards']],
        depth_topics=[source[0] for name, source in DEPTH_CAMERA_SOURCES.items() if name in settings['enabled_cards']],
        action_state_topics=[entry['topic'] for entry in ACTION_STATE_TOPICS] if 'action_states' in settings['enabled_cards'] else (),
    )
    tasks = []
    runner = None
    adapter = None
    loop = asyncio.get_running_loop()
    stopping = asyncio.Event()
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(signum, stopping.set)
        async with aiohttp.ClientSession(trust_env=False,
                timeout=aiohttp.ClientTimeout(total=8)) as session:
            adapter = Adapter(publisher.publish, settings, session=session)
            adapter.arm_servo.publisher = publisher
            if 'head_visual_follow' in adapter.enabled:
                from head_follow.runtime import Runtime
                adapter.follow_runtime = Runtime(adapter, publisher)
                adapter.follow_runtime.launch()
            ca = os.environ.get('AGENT_CORE_CA_CERT')
            if ca:
                adapter.core_ssl = ssl.create_default_context(cafile=ca)
            app = web.Application(client_max_size=16 * 1024)
            app.router.add_post('/mcp', adapter.rpc)
            app.router.add_get('/health', adapter.health)
            runner = web.AppRunner(app, access_log=None)
            await runner.setup()
            await web.TCPSite(runner, '127.0.0.1', PORT).start()
            LOG.info('TRON2 MCP on loopback:%s; sensor poll interval %ss',
                     PORT, settings['poll_interval_seconds'])
            tasks = [asyncio.create_task(adapter.reader.run(session)),
                     asyncio.create_task(adapter.publish_loop()),
                     asyncio.create_task(adapter.register_loop(session)),
                     asyncio.create_task(stopping.wait()),
                     asyncio.create_task(identify_configuration(adapter.reader))]
            try:
                # One-shot identification finishing must not stop the services.
                done, _ = await asyncio.wait(tasks[:-1], return_when=asyncio.FIRST_COMPLETED)
                for task in done:
                    task.result()
            finally:
                await adapter.close_lower(shutting_down=True)
                if adapter.eef is not None:
                    await adapter.eef.close()
                await adapter.arm_servo.close()
                if adapter.follow_runtime is not None:
                    await adapter.follow_runtime.close()
                await asyncio.gather(*(stream.close() for stream in adapter.cameras.values()))
                await asyncio.gather(*(stream.close() for stream in adapter.depth_cameras.values()))
                if adapter.action_states is not None:
                    await adapter.action_states.stop_async()
                if adapter.bridge is not None:
                    await adapter.bridge.close_async()
                await adapter.motion.close()
                await adapter.head.close()
                for owner in adapter.grippers.values():
                    await owner.close()
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
    finally:
        if adapter is not None and adapter.follow_runtime is not None:
            await adapter.follow_runtime.close()
        if adapter is not None:
            await adapter.close_lower(shutting_down=True)
            if adapter.eef is not None:
                await adapter.eef.close()
            if adapter.action_states is not None:
                await adapter.action_states.stop_async()
            if adapter.bridge is not None:
                await adapter.bridge.close_async()
            await adapter.arm_servo.close()
        if runner:
            await runner.cleanup()
        publisher.close()
        for signum in (signal.SIGINT, signal.SIGTERM):
            loop.remove_signal_handler(signum)


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(levelname)s [tron2] %(message)s')
    asyncio.run(run())
