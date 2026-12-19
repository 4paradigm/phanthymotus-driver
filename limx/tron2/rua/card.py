"""Motus contract. Only the shell lifecycle is available at this stage."""

ACTIONS = ('info', 'start', 'stop')


def tool(metadata):
    return {
        'name': 'rua',
        'type': 'actuator',
        'multiInstance': False,
        'description': 'TRON2 RUA 服务：查看状态、启动或停止空壳服务，不控制机器人。',
        'inputSchema': {
            'type': 'object',
            'additionalProperties': False,
            'properties': {
                'action': {'type': 'string', 'enum': list(ACTIONS), 'default': 'info'},
                **metadata,
            },
        },
    }


def validate(args):
    if args.get('action', 'info') not in ACTIONS:
        raise ValueError('Unsupported RUA action')
