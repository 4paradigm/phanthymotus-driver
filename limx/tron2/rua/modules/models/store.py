"""Atomic JSON persistence for model profiles (single-process store)."""

from __future__ import annotations

import json
from pathlib import Path
from threading import RLock
from typing import Any
from uuid import uuid4

from ...core.storage import atomic_write_json
from .contracts import ProfileEdit, ResolvedProfile, required_tier

VERSION = 4


class ConfigError(Exception):
    def __init__(self, detail: str, status: int = 422):
        self.detail = detail
        self.status = status
        super().__init__(detail)


class Store:
    def __init__(self, directory: Path):
        directory = Path(directory)
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path = directory / 'profiles.json'
        self.lock = RLock()
        if not self.path.exists():
            self._save({'version': VERSION, 'default_id': None, 'profiles': {}})

    def _read(self) -> dict[str, Any]:
        return json.loads(self.path.read_text(encoding='utf-8'))

    def _save(self, data: dict[str, Any]) -> None:
        atomic_write_json(self.path, data, mode=0o600)

    @staticmethod
    def _public(profile: dict[str, Any]) -> dict[str, Any]:
        # Optional generation settings may be absent on existing v4 profiles.
        fields = {field: profile.get(field) for field in ResolvedProfile.model_fields}
        if fields['service_tier'] is None and isinstance(fields.get('model'), str):
            fields['service_tier'] = required_tier(fields['model'])
        return fields

    def catalog(self) -> dict[str, Any]:
        with self.lock:
            data = self._read()
            profiles = [
                dict(self._public(p), id=uid, configured=bool(p.get('api_key')))
                for uid, p in data.get('profiles', {}).items()
            ]
            return {'default_id': data.get('default_id'), 'profiles': profiles}

    @staticmethod
    def _find(items: dict[str, Any], uid: str | None) -> dict[str, Any]:
        if not uid or uid not in items:
            raise ConfigError('模型配置不存在', 404)
        return items[uid]

    def resolve(self, uid: str | None = None) -> tuple[str, ResolvedProfile, str]:
        with self.lock:
            data = self._read()
            target = uid or data.get('default_id')
            if not target:
                raise ConfigError('尚未配置默认模型，请先添加模型配置', 404)
            raw = self._find(data.get('profiles', {}), target)
            key = raw.get('api_key', '')
            if not key:
                raise ConfigError('请配置此模型的 API Key', 409)
            try:
                profile = ResolvedProfile(**self._public(raw))
            except ValueError:
                raise ConfigError('已保存的模型参数无效，请检查协议和服务等级后重新保存') from None
            return target, profile, key

    def put(self, edit: ProfileEdit, uid: str | None = None) -> str:
        with self.lock:
            data = self._read()
            profiles = data.setdefault('profiles', {})
            old = self._find(profiles, uid) if uid else {}
            record = edit.model_dump()
            if not edit.api_key:
                old_key = old.get('api_key', '')
                if old.get('base_url') != edit.base_url or not old_key:
                    raise ConfigError('新增模型或更换 Base URL 时，请填写对应的 API Key')
                record['api_key'] = old_key
            if not record['name']:
                record['name'] = old['name'] if old.get('model') == edit.model else edit.model
            uid = uid or uuid4().hex
            profiles[uid] = record
            if not data.get('default_id'):
                data['default_id'] = uid
            self._save(data)
            return uid

    def set_default(self, uid: str) -> None:
        with self.lock:
            data = self._read()
            self._find(data.get('profiles', {}), uid)
            data['default_id'] = uid
            self._save(data)

    def delete(self, uid: str) -> None:
        with self.lock:
            data = self._read()
            remaining = data.get('profiles', {})
            self._find(remaining, uid)
            if data.get('default_id') == uid and len(remaining) > 1:
                raise ConfigError('请先指定另一个默认模型', 409)
            del remaining[uid]
            if not remaining:
                data['default_id'] = None
            self._save(data)
