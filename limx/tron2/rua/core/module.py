"""Generic FastAPI shell and Tab module mounting. Zero business-module knowledge."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
from typing import Sequence

from fastapi import APIRouter, FastAPI
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

WEB = Path(__file__).parent / 'web'


@dataclass(frozen=True)
class Module:
    id: str
    label: str
    router: APIRouter
    web: Path


def create_shell(modules: Sequence[Module]) -> FastAPI:
    app = FastAPI(title='RUA', version='0.2.0', docs_url=None, redoc_url=None)
    tabs = []
    installed = set()

    for module in modules:
        name = module.id
        if not re.fullmatch(r'[a-z][a-z0-9_-]*', name) or name in installed:
            raise ValueError(f'Invalid or duplicate module: {name}')
        installed.add(name)
        if not (module.web / 'index.js').is_file():
            raise ValueError(f'Missing web entry: {name}')
        app.include_router(module.router, prefix=f'/api/{name}', tags=[name])
        app.mount(f'/tabs/{name}', StaticFiles(directory=module.web), name=name)
        tabs.append({'id': name, 'label': module.label, 'entry': f'/tabs/{name}/index.js'})

    @app.exception_handler(RequestValidationError)
    async def invalid(_request, exc):
        fields = ['.'.join(map(str, e['loc'][1:])) for e in exc.errors()]
        return JSONResponse({'detail': '请检查请求参数 ' + ', '.join(fields)}, status_code=422)

    @app.get('/api/health')
    def health():
        return {'ready': True, 'ok': True, 'pid': os.getpid(), 'modules': sorted(installed)}

    @app.get('/api/modules')
    def manifest():
        return {'modules': tabs}

    @app.get('/', include_in_schema=False)
    def home():
        return FileResponse(WEB / 'index.html')

    app.mount('/shell', StaticFiles(directory=WEB), name='shell')
    return app
