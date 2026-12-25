"""Motus card interface for the RUA subprocess."""

from . import PORT

PARAMETERS = {
    'instruction': {
        'type': 'string',
        'description': '任务指令。开启新任务并替换当前任务。',
    },
}


def tool():
    actions = {
        'run': {
            'params': ['instruction'],
            'required': ['instruction'],
            'description': '开启一个新任务，替换当前任务。',
        },
        'status': {
            'params': [],
            'readOnly': True,
            'description': '查询当前任务状态（执行中 running / 未执行 idle）。',
        },
        'cancel': {
            'params': [],
            'description': '取消当前任务。',
        },
    }
    return {
        'name': 'rua',
        'type': 'actuator',
        'multiInstance': False,
        'description': f'RUA 任务管理接口，与独立 Web 服务（端口 {PORT}）共享当前任务。',
        'inputSchema': {
            'type': 'object',
            'required': ['action'],
            'additionalProperties': False,
            'properties': {
                'action': {'type': 'string', 'enum': list(actions)},
                **PARAMETERS,
            },
            'x-action-params': actions,
        },
    }


def command(action, args):
    if action == 'run':
        return {'action': 'run', 'instruction': args.get('instruction', '')}
    if action in ('status', 'cancel', 'start', 'stop', 'info'):
        return {'action': action}
    raise ValueError(f'Unsupported RUA action: {action}')


async def execute(runtime, action, **params):
    if action in ('start', 'stop'):
        return {'state': 'ready' if action == 'start' else 'idle'}
    if action in ('status', 'info'):
        data = await runtime.request('GET', 'status')
    else:
        data = await runtime.request('POST', action, params)
    return {'state': data['state']}
