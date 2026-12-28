"""Named arm gestures backed by this robot's validated teaching assets."""
from __future__ import annotations

import json
import os
import re
import stat
from itertools import islice

from common.vendor_runtime import action_schema, tool
from common.skill_workbench.service import ASSET_SCHEMA

from .teach import COMPLETION_TIMEOUT, speed_scale_field, validate_speed_scale
from .teaching import KuavoTeachingAdapter, KuavoTeachingWorkbench


class _GestureAdapter(KuavoTeachingAdapter):
    def stop(self):
        # A local cancel belongs to this player. It must not stop a different
        # teaching session or a PICO recording just because this card is idle.
        # Cancellation must also reach a play still inside validation/prepare.
        self.epoch += 1
        self.preview = None
        playback = self.player.stop()
        return {'state': 'idle', 'busy': playback['playing'],
                'authority_released': not playback['playing'], 'physical_stop_confirmed': False}


class _GestureWorkbench(KuavoTeachingWorkbench):
    def __init__(self, adapter, directory, name):
        super().__init__(adapter, directory, name)
        self._catalogue_cache = ((), 0, False)

    def _read_asset(self, asset_id):
        asset, recording = super()._read_asset(asset_id)
        if asset.get('effect_confirmed') is not True or asset.get('trial', {}).get('status') != 'completed':
            raise ValueError('successful_local_trial_and_effect_confirmation_required')
        recording['gesture_metadata'] = asset['metadata']
        return asset, recording

    def _execution_policy(self, args):
        # The gesture card always requires this execution's explicit consent.
        return {'enabled': False, 'source': 'manual', 'binding_changed': False, 'supported': False}

    def _play(self, recording, args, purpose, draft_id=None):
        # Busy checks live in adapter.info()/playback_active(), which asks this
        # card's playing(). info reads Player.status directly, so a draft
        # observer and TeachingPlugin.pending/last_run are unnecessary here.
        result = self.adapter.play(recording['filename'], dict(args,
            _recording_sha256=recording['sha256'],
            _preview_scope=('gesture', args['asset_id'], recording['gesture_metadata'])))
        result['gesture_metadata'] = recording['gesture_metadata']
        return result

    def catalogue(self):
        """Return a copy of the published snapshot without filesystem reads."""
        gestures, rejected, truncated = self._catalogue_cache
        return [dict(entry) for entry in gestures], rejected, truncated

    def refresh_catalogue(self):
        """Refresh bounded labels on start/list. Preview/play validate again."""
        gestures, rejected, scanned, truncated = [], 0, 0, False
        try:
            # scandir stays lazy even for a directory with many unrelated files.
            with os.scandir(self.directory) as paths:
                for path in islice(paths, 256):
                    scanned += 1
                    if not re.fullmatch(r'[a-f0-9]{32}\.json', path.name):
                        continue
                    try:
                        fd = os.open(path.path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
                        with os.fdopen(fd, 'r', encoding='utf-8') as stream:
                            info = os.fstat(stream.fileno())
                            if not stat.S_ISREG(info.st_mode) or info.st_size > 32768:
                                raise ValueError('invalid_teaching_asset')
                            asset = json.load(stream)
                        ident = path.name[:-5]
                        if (asset.get('schema') != ASSET_SCHEMA or asset.get('id') != ident
                                or asset.get('adapter') != self.name or asset.get('effect_confirmed') is not True
                                or asset.get('trial', {}).get('status') != 'completed'):
                            raise ValueError('unverified_gesture')
                        name = asset['metadata']['name']
                        if not isinstance(name, str) or not name.strip() or len(name) > 128:
                            raise ValueError('invalid_gesture_name')
                        gestures.append({'gesture': ident, 'name': name,
                                         'description': str(asset['metadata'].get('description', ''))[:1000],
                                         'conditions': str(asset['metadata'].get('conditions', ''))[:1000],
                                         'recording_validation': 'required_on_preview_and_play'})
                    except (ValueError, OSError, KeyError, TypeError, AttributeError, RecursionError):
                        rejected += 1
                    if len(gestures) >= 128:
                        truncated = True
                        break
                truncated = truncated or scanned == 256
        except FileNotFoundError:
            pass
        except OSError:
            gestures, rejected = [], rejected + 1
        # Atomic snapshot publication keeps tools/list independent of a refresh.
        self._catalogue_cache = (tuple(sorted(gestures, key=lambda item: (item['name'], item['gesture']))),
                                 rejected, truncated)
        return self.catalogue()


class ArmGesturePlugin:
    PREFIX = 'arm_gesture'
    HINT = '在 kuavo5w_teaching 中录制或导入动作，完成本机试运行并确认效果后保存。执行本卡 list 刷新目录，再刷新工具列表更新下拉菜单。'
    ACTIONS = {
        'start': ([], '启用动作卡'),
        'info': ([], '查看动作状态'),
        'list': ([], '查看本机已验证的动作目录'),
        'preview': (['gesture', 'speed_scale'], '预览所选动作，不发送运动指令'),
        'play': (['gesture', 'speed_scale', 'preview_id', 'confirm', 'workspace_clear', 'take_control'],
                 '确认本次路径与双臂接管后执行动作'),
        'cancel': ([], '取消本卡回放'),
        'stop': ([], '停止本卡回放'),
        'stop_move': ([], '请求全身软件暂停'),
    }

    def __init__(self, bundle, *, control=None, recorder=None, skills_directory=None,
                 asset_tool='kuavo5w_teaching'):
        self.bundle = bundle
        self.workbench = None
        self.adapter = None
        if recorder is not None and skills_directory is not None:
            self.adapter = _GestureAdapter(bundle, recorder, control, tool_name=self.PREFIX)
            # Assets keep their original teaching namespace and validation.
            self.workbench = _GestureWorkbench(self.adapter, skills_directory, asset_tool)
            self.workbench.refresh_catalogue()

    def _catalogue(self):
        return self.workbench.catalogue() if self.workbench else ([], 0, False)

    def get_tool(self):
        choices, _, _ = self._catalogue()
        gesture = {'type': 'string', 'title': '手臂动作', 'description': self.HINT}
        if choices:
            gesture.update(enum=[entry['gesture'] for entry in choices],
                           oneOf=[{'const': entry['gesture'], 'title': entry['name']} for entry in choices])
        fields = {
            'gesture': gesture,
            'speed_scale': speed_scale_field(),
            'preview_id': {'type': 'string', 'title': '预览编号', 'description': '同一动作及倍率的本次预览编号，60 秒内有效'},
            'confirm': {'type': 'boolean', 'title': '确认执行', 'default': False,
                        'description': '本次执行已得到用户明确确认'},
            'workspace_clear': {'type': 'boolean', 'title': '路径与空间已确认', 'default': False,
                                'description': '包含移向录制起点及整段动作路径'},
            'take_control': {'type': 'boolean', 'title': '确认接管双臂', 'default': False},
        }
        schema = action_schema(self.ACTIONS, fields)
        schema['additionalProperties'] = False
        schema['properties']['action']['oneOf'] = [
            {'const': action, 'title': title} for action, (_, title) in self.ACTIONS.items()]
        schema['x-action-params']['preview']['required'] = ['gesture']
        schema['x-action-params']['play']['required'] = [
            'gesture', 'preview_id', 'confirm', 'workspace_clear', 'take_control']
        schema.update({'x-resource': ['arm_l', 'arm_r'], 'x-is-dangerous': True,
                       'x-completion': {'actions': ['play'], 'timeout': COMPLETION_TIMEOUT},
                       'x-hooks': {hook: {'action': 'stop'}
                                   for hook in ('on_interrupt_motion', 'on_interrupt_all')},
                       'x-stop': {'pending_flags': {'busy': True, 'authority_released': False}}})
        return tool(self.PREFIX, 'actuator', '库瓦索 5-W 双臂预设动作，复用本机已试运行并保存的技能。' + self.HINT, schema)

    def start(self):
        if self.workbench:
            self.workbench.start()
            self.workbench.refresh_catalogue()
        return {'state': 'ready'}

    def stop(self):
        return self.adapter.stop() if self.adapter else {'state': 'idle'}

    def playing(self):
        return bool(self.adapter and self.adapter.player.status()['playing'])

    def response_sent(self, action_id):
        if self.adapter:
            self.adapter.player.response_sent(action_id)

    def dispatch(self, action, args):
        try:
            if action == 'start':
                return self.start()
            if action in ('stop', 'cancel'):
                return self.stop()
            if action == 'stop_move':
                result = self.bundle.pause('arm_gesture_stop_requested')
                self.stop()
                return result
            if action in ('info', 'list'):
                if action == 'list' and self.workbench:
                    self.workbench.refresh_catalogue()
                choices, rejected, truncated = self._catalogue()
                player = self.adapter.player.status() if self.adapter else {}
                live = bool(self.adapter and self.adapter.control and self.adapter.control.motion_ready)
                return {'state': 'running' if player.get('playing') else 'ready',
                        'gestures': choices, 'rejected_assets': rejected, 'catalogue_truncated': truncated,
                        'motion_available': live,
                        'dependency_error': None if live else 'explicit_live_teleop_and_saved_assets_required',
                        'busy': bool(player.get('playing')), 'playback': player, 'hint': self.HINT}
            if action not in ('preview', 'play'):
                raise ValueError('unknown_arm_gesture_action')
            if self.workbench is None:
                raise ValueError('arm_gesture_dependencies_unavailable')
            if action == 'play' and any(args.get(key) is not True
                                       for key in ('confirm', 'workspace_clear', 'take_control')):
                raise ValueError('explicit_gesture_confirmation_required')
            speed = validate_speed_scale(args.get('speed_scale', 1.))
            internal = {'asset_id': args.get('gesture'), 'speed_scale': speed}
            if action == 'play':
                internal.update(execute=True, preview_id=args.get('preview_id'),
                                workspace_clear=True, take_control=True)
            result = self.workbench.dispatch('run' if action == 'play' else 'preview', internal)
            result['gesture'] = result.get('asset_id', internal['asset_id'])
            if result.get('executed') is False:
                result['state'] = 'previewed'
                result['execution_arguments'] = {'gesture': result['asset_id'], 'speed_scale': speed,
                    'preview_id': result['preview_id'], 'confirm': False, 'workspace_clear': False,
                    'take_control': False}
            return result
        except (ValueError, RuntimeError, OSError, KeyError, TypeError, AttributeError) as exc:
            return {'state': 'error', 'error': str(exc)[:512]}
