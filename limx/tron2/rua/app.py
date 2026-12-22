"""Standalone RUA Web application (minimal shell)."""

import os
from pathlib import Path

from aiohttp import web


class TaskService:
    """In-memory single-conversation state owned by the RUA subprocess."""

    def __init__(self):
        self.instruction = ''

    def status(self):
        return {
            'state': 'running' if self.instruction else 'idle',
            'instruction': self.instruction,
        }

    def run(self, instruction):
        text = instruction.strip() if isinstance(instruction, str) else ''
        if not text:
            raise ValueError('请填写任务指令')
        self.instruction = text
        return self.status()

    def cancel(self):
        self.instruction = ''
        return self.status()


def create_app(service=None):
    service = service or TaskService()
    app = web.Application()

    async def index(_request):
        return web.FileResponse(Path(__file__).with_name('index.html'))

    async def health(_request):
        return web.json_response({'ready': True, 'pid': os.getpid()})

    async def status(_request):
        return web.json_response(service.status())

    async def run(request):
        try:
            body = await request.json()
            data = service.run(body.get('instruction'))
        except (ValueError, AttributeError) as exc:
            return web.json_response({'error': str(exc)}, status=400)
        return web.json_response(data)

    async def cancel(_request):
        return web.json_response(service.cancel())

    app.router.add_get('/', index)
    app.router.add_get('/api/health', health)
    app.router.add_get('/api/status', status)
    app.router.add_post('/api/run', run)
    app.router.add_post('/api/cancel', cancel)
    return app
