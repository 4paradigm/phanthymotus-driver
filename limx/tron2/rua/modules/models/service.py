"""Combine profile storage with provider calls and dialogue sessions."""

from __future__ import annotations

import asyncio
import base64
from io import BytesIO
from typing import Any

from PIL import Image

from . import providers
from .capabilities import normalize_catalog
from .contracts import DiscoveryRequest, GenerationOptions, Prompt, Result
from .dialogue import Dialogue
from .providers.catalog import fetch_catalog
from .store import ConfigError, Store


def parse_image(data: str | None) -> tuple[str, bytes] | None:
    if not data:
        return None
    prefix, _, encoded = data.partition(',')
    try:
        raw = base64.b64decode(encoded, validate=True)
        if not raw or len(raw) > 4 * 1024 * 1024:
            raise ValueError()
        with Image.open(BytesIO(raw), formats=['JPEG', 'PNG', 'WEBP']) as image:
            mime = Image.MIME[image.format]
            if (
                prefix != f'data:{mime};base64'
                or image.width * image.height > 16_000_000
                or getattr(image, 'is_animated', False)
            ):
                raise ValueError()
            image.verify()
        return mime, raw
    except (ValueError, OSError, SyntaxError, Image.DecompressionBombError):
        raise ConfigError('请上传不超过 4 MiB、1600 万像素的静态 JPG、PNG 或 WebP 图片') from None


class ModelService:
    def __init__(self, store: Store):
        self.store = store
        self._limit = asyncio.Semaphore(4)
        self._discovery = asyncio.Semaphore(4)

    async def discover(self, request: DiscoveryRequest) -> dict[str, Any]:
        key = request.api_key
        if not key:
            if not request.profile_id:
                raise ConfigError('请先填写 API Key')
            _, profile, key = self.store.resolve(request.profile_id)
            if request.base_url != profile.base_url:
                raise ConfigError('更换 Base URL 后请重新填写 API Key')
        if self._discovery.locked():
            raise ConfigError('模型目录查询繁忙，请稍后再试', 429)
        async with self._discovery:
            raw = await fetch_catalog(request.base_url, key, model=request.model)
            return normalize_catalog(raw, key)

    async def generate(
        self,
        request: Prompt,
        profile_id: str | None = None,
        *,
        probe: bool = False,
    ) -> Result:
        if self._limit.locked():
            raise ConfigError('模型请求繁忙，请稍后再试', 429)
        async with self._limit:
            uid, cfg, key = self.store.resolve(profile_id)
            image = await asyncio.to_thread(parse_image, request.image)
            options = cfg.model_dump(include=set(GenerationOptions.model_fields), exclude_none=True)
            if probe:
                # A smoke test must stay short even if the saved prompt or thinking budget is large.
                options.pop('system_prompt', None)
                if options.pop('budget_tokens', None):
                    options.pop('thinking', None)
            result = await providers.generate(
                protocol=cfg.protocol,
                base_url=cfg.base_url,
                api_key=key,
                model=cfg.model,
                prompt=request.prompt,
                image=image,
                max_tokens=min(cfg.max_tokens, 512) if probe else cfg.max_tokens,
                timeout_s=cfg.timeout_s,
                **options,
            )
            return Result(profile_id=uid, model=cfg.model, **result)

    def catalog(self) -> dict[str, Any]:
        return self.store.catalog()

    def dialogue(self, profile_id: str | None = None) -> Dialogue:
        try:
            return Dialogue(*self.store.resolve(profile_id))
        except ConfigError as exc:
            raise ValueError(exc.detail) from None
