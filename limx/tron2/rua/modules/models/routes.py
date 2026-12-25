"""FastAPI routes for the models module."""

from __future__ import annotations

from fastapi import APIRouter, Request
from fastapi.responses import JSONResponse
from fastapi.routing import APIRoute

from .capabilities import OPTIONS
from .contracts import DiscoveryRequest, ProfileEdit, Prompt, Result
from .providers import ProviderError
from .service import ModelService
from .store import ConfigError


class SafeRoute(APIRoute):
    def get_route_handler(self):
        handle = super().get_route_handler()

        async def request_handler(request: Request):
            try:
                response = await handle(request)
            except ConfigError as exc:
                response = JSONResponse({'code': 'config', 'detail': exc.detail}, status_code=exc.status)
            except ProviderError as exc:
                response = JSONResponse({'code': exc.code, 'detail': exc.message}, status_code=exc.status)
            response.headers.setdefault('Cache-Control', 'no-store')
            return response

        return request_handler


def routes(service: ModelService) -> APIRouter:
    router = APIRouter(route_class=SafeRoute)
    store = service.store

    @router.get('')
    def catalog():
        return store.catalog()

    @router.get('/options')
    def options():
        return OPTIONS

    @router.post('/discover')
    async def discover(request: DiscoveryRequest):
        return await service.discover(request)

    @router.post('')
    def create(profile: ProfileEdit):
        return {'id': store.put(profile)}

    @router.put('/{uid}')
    def update(uid: str, profile: ProfileEdit):
        return {'id': store.put(profile, uid)}

    @router.delete('/{uid}')
    def delete(uid: str):
        store.delete(uid)
        return {'deleted': True}

    @router.post('/{uid}/default')
    def change_default(uid: str):
        store.set_default(uid)
        return {'default_id': uid}

    @router.post('/{uid}/test')
    async def test_connection(uid: str) -> Result:
        return await service.generate(Prompt(prompt='Reply only with OK.'), uid, probe=True)

    @router.post('/{uid}/generate')
    async def generate(uid: str, request: Prompt) -> Result:
        return await service.generate(request, uid)

    @router.post('/generate')
    async def generate_default(request: Prompt) -> Result:
        return await service.generate(request)

    return router
