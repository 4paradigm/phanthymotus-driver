"""Public input/output types and validation for model profiles and requests."""

from __future__ import annotations

from typing import Literal, Optional
from urllib.parse import urlsplit

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

APIProtocol = Literal['responses', 'messages']

EFFORTS: dict[str, tuple[str, ...]] = {
    'responses': ('none', 'minimal', 'low', 'medium', 'high', 'xhigh', 'max'),
    'messages': ('low', 'medium', 'high', 'xhigh', 'max'),
}
TIERS: dict[str, tuple[str, ...]] = {
    'responses': ('auto', 'default', 'flex', 'priority'),
    'messages': ('auto', 'standard_only'),
}
REQUIRED_TIERS: dict[str, str] = {
    'codex-fast/': 'priority',
    'codex-ultrafast/': 'ultrafast',
}
MODEL_PATTERN = r'^[^\s\x00-\x1f\x7f]+$'


def required_tier(model: str) -> str | None:
    return next((tier for prefix, tier in REQUIRED_TIERS.items() if model.startswith(prefix)), None)


def resolve_tier(protocol: str, model: str, tier: str | None) -> str | None:
    required = required_tier(model)
    if required:
        if protocol != 'responses' or tier not in (None, required):
            raise ValueError(f'此模型必须使用 Responses 且 service_tier={required}')
        return required
    if tier is not None and tier not in TIERS[protocol]:
        raise ValueError('Invalid service tier')
    return tier


def normalize_url(value: str, protocol: APIProtocol | None = None) -> str:
    value = value.rstrip('/')
    u = urlsplit(value)
    try:
        port = u.port
    except ValueError:
        raise ValueError('Invalid gateway URL') from None
    if (
        u.scheme not in ('http', 'https')
        or not u.hostname
        or port == 0
        or u.username is not None
        or any(c in value for c in '?#\\')
        or any(c.isspace() or not c.isprintable() for c in value)
        or any(part in ('.', '..') for part in u.path.split('/'))
    ):
        raise ValueError('Invalid gateway URL')
    for endpoint in ('messages', 'responses'):
        suffix = '/v1/' + endpoint
        if value.endswith(suffix):
            if protocol and endpoint != protocol:
                raise ValueError('URL and protocol do not match')
            return value.removesuffix(suffix)
    return value.removesuffix('/v1')


class Credential(BaseModel):
    model_config = ConfigDict(extra='forbid', str_strip_whitespace=True)
    api_key: str = Field(default='', max_length=1024, repr=False)

    @field_validator('api_key')
    @classmethod
    def check_key(cls, value: str) -> str:
        if value and (not value.isascii() or not value.isprintable() or ' ' in value):
            raise ValueError('invalid credential')
        return value


class DiscoveryRequest(Credential):
    profile_id: str | None = Field(default=None, min_length=1, max_length=128)
    base_url: str = Field(min_length=1, max_length=1024)
    model: str | None = Field(default=None, max_length=256, pattern=MODEL_PATTERN)

    @field_validator('base_url')
    @classmethod
    def check_url(cls, value: str) -> str:
        return normalize_url(value)


class GenerationOptions(BaseModel):
    model_config = ConfigDict(extra='forbid', str_strip_whitespace=True)
    temperature: Optional[float] = Field(default=None, ge=0, le=1)
    top_p: Optional[float] = Field(default=None, gt=0, le=1)
    top_k: int | None = Field(default=None, ge=1)
    effort: str | None = None
    verbosity: Literal['low', 'medium', 'high'] | None = None
    thinking: Literal['adaptive', 'disabled', 'enabled'] | None = None
    budget_tokens: int | None = Field(default=None, ge=1024)
    system_prompt: str | None = Field(default=None, max_length=16000)
    image_detail: Literal['auto', 'low', 'high', 'original'] | None = None
    service_tier: str | None = None


class ResolvedProfile(GenerationOptions):
    name: str = Field(default='', max_length=256)
    model: str = Field(min_length=1, max_length=256, pattern=MODEL_PATTERN)
    protocol: APIProtocol
    base_url: str = Field(min_length=1, max_length=1024)
    max_tokens: int = Field(default=32_000, ge=32, le=256_000)
    timeout_s: int = Field(default=600, ge=5, le=3600)

    @model_validator(mode='after')
    def validate_options(self) -> ResolvedProfile:
        if sum(x is not None for x in (self.temperature, self.top_p, self.top_k)) > 1:
            raise ValueError('Choose one sampling parameter')
        if self.effort is not None and self.effort not in EFFORTS[self.protocol]:
            raise ValueError('Invalid effort for this protocol')
        self.service_tier = resolve_tier(self.protocol, self.model, self.service_tier)
        if self.protocol == 'responses':
            if self.thinking or self.budget_tokens or self.top_k:
                raise ValueError('Messages-only option')
        elif self.verbosity or self.image_detail:
            raise ValueError('Responses-only option')
        if self.thinking == 'enabled':
            if self.budget_tokens is None or self.budget_tokens >= self.max_tokens or self.effort:
                raise ValueError('Use a budget below max_tokens without effort')
        elif self.budget_tokens is not None:
            raise ValueError('budget_tokens requires enabled thinking')
        if self.thinking in ('enabled', 'adaptive') and any(
            x is not None for x in (self.temperature, self.top_p, self.top_k)
        ):
            raise ValueError('Use default sampling with extended thinking')
        return self

    @field_validator('base_url')
    @classmethod
    def check_url(cls, value: str, info) -> str:
        return normalize_url(value, info.data.get('protocol'))


class ProfileEdit(ResolvedProfile, Credential):
    pass


class Prompt(BaseModel):
    model_config = ConfigDict(extra='forbid', str_strip_whitespace=True)

    prompt: str = Field(min_length=1, max_length=16000)
    image: Optional[str] = Field(default=None, max_length=5_600_000, repr=False)


class Usage(BaseModel):
    input_tokens: Optional[int] = None
    output_tokens: Optional[int] = None
    reasoning_tokens: Optional[int] = None
    cached_tokens: Optional[int] = None


class Result(BaseModel):
    reported_effort: str | None = None
    profile_id: str
    model: str
    text: str
    usage: Usage
    finish_reason: str
    elapsed_ms: int
