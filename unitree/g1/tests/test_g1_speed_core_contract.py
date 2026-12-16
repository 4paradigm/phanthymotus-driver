"""Exercise the actual Core resource barrier functions without SDK or networking."""
import ast
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from common.skill_workbench import TeachingPlugin
from teaching import G1TeachingAdapter
from playback_speed import PlaybackSpeedCard


def load_functions(path, names, namespace):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    selected = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name in names]
    assert {node.name for node in selected} == set(names)
    exec(compile(ast.Module(body=selected, type_ignores=[]), str(path), 'exec'), namespace)


def test_speed_dispatch_passes_core_barrier_while_teaching_owns_arms(monkeypatch, tmp_path):
    root = os.environ.get('TEACHING_CORE_ROOT')
    if not root:
        pytest.skip('set TEACHING_CORE_ROOT to run against the actual Core checkout')
    source = Path(root) / 'agent-core/src'
    pending = {'teaching-action': object()}
    resources = {'teaching-action': frozenset({'arm_l', 'arm_r'})}
    core = {'_pending_actions': pending, '_pending_resources': resources}
    load_functions(source / 'mcp_client.py',
                   ('parse_resources', 'resources_conflict', 'conflicting_pending'), core)

    calls = []
    trajectory = SimpleNamespace(
        set_speed=lambda value: calls.append(value) or {'speed_scale': value})
    control = SimpleNamespace(trajectory=trajectory)
    speed = PlaybackSpeedCard(control)
    teaching = TeachingPlugin(SimpleNamespace(title='G1', resources=G1TeachingAdapter.resources),
                              tmp_path, 'g1_teaching')
    speed_name = 'mcp__g1__motion_speed_control'
    teaching_name = 'mcp__g1__g1_teaching'
    meta = {}
    for name, tool in ((speed_name, speed.get_tool()), (teaching_name, teaching.get_tools()[0])):
        meta[name] = {'type': tool['type'],
                      'resource': core['parse_resources'](tool['inputSchema'].get('x-resource'))}
    registry = {'g1': {'tool_meta': meta}}
    llm = {'mcp_client': SimpleNamespace(registry=registry)}
    monkeypatch.setitem(sys.modules, 'hooks', SimpleNamespace(is_interrupt_binding=lambda *_: False))
    load_functions(source / 'event/llm.py', ('_needs_barrier',), llm)

    def dispatch(name, args):
        needs, want = llm['_needs_barrier'](name, args)
        if needs and core['conflicting_pending'](want):
            return {'blocked': True}
        return speed.dispatch(args['action'], args)

    for action, args in (('set_speed', {'speed_scale': .5}), ('preset', {'preset': '1x'})):
        result = dispatch(speed_name, {'action': action, **args})
        assert result['speed_scale'] in (.5, 1.)
        assert 'teaching-action' in pending
    assert calls == [.5, 1.]
    assert dispatch(teaching_name, {'action': 'run'}) == {'blocked': True}
    meta[speed_name]['resource'] = None
    assert dispatch(speed_name, {'action': 'set_speed', 'speed_scale': .5}) == {'blocked': True}
