"""Thin Motus HTTP bridge adapting AgentPort to /api/status, /api/run, /api/cancel."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter
from fastapi.responses import JSONResponse
from pydantic import BaseModel

from .core.ports import AgentPort


class RunRequest(BaseModel):
    instruction: str = ''
    mode: Optional[str] = None


def create_motus_router(agent: AgentPort) -> APIRouter:
    router = APIRouter(prefix='/api', tags=['motus'])

    def snapshot():
        info = agent.status()
        running = bool(info.get('active'))
        return {
            'state': 'running' if running else 'idle',
            'instruction': info.get('instruction', '') if running else '',
        }

    @router.get('/status')
    async def status():
        return snapshot()

    @router.post('/run')
    async def run(body: RunRequest):
        try:
            await agent.run_instruction(body.instruction, mode=body.mode)
        except ValueError as exc:
            return JSONResponse({'error': str(exc)}, status_code=400)
        return snapshot()

    @router.post('/cancel')
    async def cancel():
        await agent.cancel(wait=True)
        return snapshot()

    return router
