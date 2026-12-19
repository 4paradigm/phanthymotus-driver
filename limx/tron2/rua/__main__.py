"""Standalone RUA shell. No imports from the driver or the robot SDK."""
import argparse
import os

from aiohttp import web

from . import DEFAULT_PORT


async def index(request):
    return web.Response(content_type='text/html', text="""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><title>TRON2 · RUA</title>
<h1>TRON2 · RUA</h1><p>服务已启动。当前仅提供状态查询，未接入机器人控制。</p>
<a href="/health">查看服务状态</a></html>""")


async def health(request):
    return web.json_response({'service': 'rua', 'pid': os.getpid(), 'state': 'ready'})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    args = parser.parse_args()
    app = web.Application()
    app.router.add_get('/', index)
    app.router.add_get('/health', health)
    web.run_app(app, host='127.0.0.1', port=args.port, access_log=None)


if __name__ == '__main__':
    main()
