"""Internal protocol adapter contract. Provider errors are safe for HTTP clients."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any


class ProviderError(Exception):
    def __init__(self, code: str, message: str, status: int = 502):
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = status


@dataclass(frozen=True)
class Request:
    model: str
    prompt: str
    max_tokens: int
    media_type: str | None
    image_b64: str | None
    effort: str | None = None
    verbosity: str | None = None
    thinking: str | None = None
    budget_tokens: int | None = None
    system_prompt: str | None = None
    image_detail: str | None = None
    top_k: int | None = None

    @property
    def image_url(self) -> str:
        return f'data:{self.media_type};base64,{self.image_b64}'


def invalid() -> ProviderError:
    return ProviderError('invalid_response', '模型响应格式不符合所选协议，请检查模型名称和接口类型。')


def blocks(value: Any) -> list[dict[str, Any]]:
    if not isinstance(value, list) or not all(isinstance(x, dict) for x in value):
        raise invalid()
    return value


def check_finish(reason: Any, allowed: tuple[str, ...]) -> None:
    if reason in ('max_tokens', 'max_output_tokens'):
        raise ProviderError('truncated', '模型输出已截断，请增大最大输出 Token 或缩短输入。')
    if reason in ('refusal', 'content_filter'):
        raise ProviderError('refused', '模型拒绝了本次请求。')
    if reason not in allowed:
        raise ProviderError('incomplete', '模型未正常结束，无法确认输出完整。')


def text_parts(parts: Any, kind: str) -> str:
    texts: list[str] = []
    for part in blocks(parts):
        if part.get('type') == 'refusal':
            raise ProviderError('refused', '模型拒绝了本次请求。')
        if part.get('type') in ('thinking', 'redacted_thinking'):
            continue
        if part.get('type') != kind or not isinstance(part.get('text'), str):
            raise invalid()
        texts.append(part['text'])
    return ''.join(texts)


def token_count(usage: Any, *path: str) -> int | None:
    for field in path:
        if not isinstance(usage, dict):
            return None
        usage = usage.get(field)
    return usage if type(usage) is int and usage >= 0 else None


def result(text: Any, finish: str, usage: Any, **details: int | None) -> dict[str, Any]:
    if not isinstance(text, str) or not text.strip():
        raise ProviderError('empty_response', '模型没有返回可显示的文本。')
    counts: dict[str, int | None] = {key: token_count(usage, key) for key in ('input_tokens', 'output_tokens')}
    counts.update({key: value for key, value in details.items() if value is not None})
    return {
        'text': text,
        'finish_reason': finish,
        'usage': counts,
    }
