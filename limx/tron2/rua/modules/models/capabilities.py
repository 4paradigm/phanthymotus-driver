"""Normalize optional Models API fields and publish protocol options / hints."""

from __future__ import annotations

import re
from typing import Any

from .contracts import EFFORTS, MODEL_PATTERN, REQUIRED_TIERS, TIERS

# Keep official reference hints separate from third-party gateway declarations.
_ASTRA = dict(
    protocols=['responses'],
    context_window=1_050_000,
    output_limit=128_000,
    efforts=['low', 'medium', 'high', 'xhigh', 'max'],
    reference_effort='medium',
    vision=True,
    sampling=False,
)

OPTIONS: dict[str, Any] = {
    'efforts': EFFORTS,
    'tiers': TIERS,
    'required_tiers': REQUIRED_TIERS,
    'references': {
        'gpt-6-astra': dict(_ASTRA, display_name='GPT-6 Astra'),
        'gpt-6.2-astra': dict(_ASTRA, display_name='GPT-6.2 Astra'),
        'claude-fable-5-2': dict(
            protocols=['messages'],
            display_name='Claude Fable 5.2',
            context_window=1_000_000,
            output_limit=128_000,
            efforts=EFFORTS['messages'],
            default_effort='high',
            thinking_modes=['adaptive'],
            vision=True,
            sampling=False,
        ),
    },
}


def _obj(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def _support(value: Any) -> bool | None:
    flag = value.get('supported') if isinstance(value, dict) else value
    return flag if isinstance(flag, bool) else None


def _number(*values: Any) -> int | None:
    return next((v for v in values if type(v) is int and 0 < v <= 1_000_000_000), None)


def _protocols(item: dict[str, Any]) -> list[str]:
    found: list[str] = []
    for field in ('supported_endpoints', 'supported_endpoint_types', 'endpoints', 'protocols', 'protocol'):
        values = item.get(field)
        for value in values if isinstance(values, list) else [values]:
            if not isinstance(value, str):
                continue
            path = value.strip('/').lower()
            for name, alias in (('responses', 'openai-responses'), ('messages', 'anthropic-messages')):
                if path in (name, 'v1/' + name, alias) and name not in found:
                    found.append(name)
    return found


def _options(spec: Any, names: tuple[str, ...], explicit: Any = None) -> list[str] | None:
    if _support(spec) is False:
        return []
    if isinstance(explicit, list):
        return [v for v in names if v in explicit] or None
    flags = {v: _support(_obj(spec).get(v)) for v in names}
    yes = [v for v, supported in flags.items() if supported]
    return yes or ([] if all(value is False for value in flags.values()) else None)


def _fields(item: dict[str, Any], key: str) -> dict[str, Any]:
    caps = _obj(item.get('capabilities'))
    effort = _obj(caps.get('effort'))
    thinking = _obj(caps.get('thinking'))
    options = item.get('supported_parameters')
    sampling = None
    if isinstance(options, list) and options:
        sampling = any(v in options for v in ('temperature', 'top_p', 'top_k'))
    tiers = item.get('supported_reasoning_efforts', item.get('reasoning_efforts', effort.get('levels')))
    default = item.get('default_reasoning_effort', effort.get('default'))
    label = item.get('display_name') or item.get('name')
    if not (
        isinstance(label, str)
        and 0 < len(label) <= 256
        and label.isprintable()
        and not (key and key in label)
    ):
        label = None
    return {
        'display_name': label,
        'output_limit': _number(
            item.get('max_output_tokens'),
            item.get('max_tokens'),
            item.get('max_completion_tokens'),
            _obj(item.get('top_provider')).get('max_completion_tokens'),
        ),
        'input_limit': _number(item.get('max_input_tokens')),
        'context_window': _number(item.get('context_window'), item.get('context_length')),
        'default_output': _number(item.get('default_max_output_tokens'), item.get('default_max_tokens')),
        'efforts': _options(caps.get('effort'), EFFORTS['responses'], tiers),
        'default_effort': default if default in EFFORTS['responses'] else None,
        'thinking_modes': (
            _options(thinking.get('types'), ('adaptive', 'enabled', 'disabled'))
            if _support(caps.get('thinking')) is not False
            else []
        ),
        'vision': _support(caps.get('image_input')),
        'sampling': sampling,
        'protocols': _protocols(item) or None,
    }


def normalize_catalog(raw: dict[str, Any], key: str) -> dict[str, Any]:
    """Only allow public, bounded fields through. Preserve unknowns by omitting them."""
    records: dict[str, dict[str, Any]] = {}
    for protocol in EFFORTS:
        for item in raw.get(protocol, []):
            uid = _obj(item).get('id')
            if not (
                isinstance(uid, str)
                and len(uid) <= 256
                and uid.isprintable()
                and not (key and key in uid)
                and re.fullmatch(MODEL_PATTERN, uid)
            ):
                continue
            record = records.setdefault(uid, {'id': uid})
            for field, value in _fields(item, key).items():
                if value is None:
                    continue
                if field == 'protocols':
                    record[field] = list(dict.fromkeys(record.get(field, []) + value))
                elif field.endswith('_limit') and field in record:
                    record[field] = min(record[field], value)
                else:
                    record[field] = value
    return {'models': list(records.values()), 'partial': bool(raw.get('partial'))}
