"""Y1 连续速度卡的画布参数、Navi 协商和工具定义。"""
from copy import deepcopy
import math

from base_servo import descriptor as base_descriptor
from common.control import parse_descriptor
from common.vendor_runtime import action_schema, tool


DEFAULT_TOPIC = '/actucore/navi/cmd'
PRESETS = {'slow': 0.15, 'normal': 0.30, 'fast': 0.50}
DEFAULT_LINEAR = 0.8
RESUME_TUNING = ('speed_preset', 'wz_limit', 'rotate_only')


def _positive(key, value, maximum=None):
    if type(value) not in (float, int) or not 0 < value < math.inf:
        raise ValueError(f'loco_servo.{key} must be a positive finite number')
    if maximum is not None and value > maximum:
        raise ValueError(f'loco_servo.{key} exceeds {maximum:g}')
    try:
        return float(value)
    except OverflowError as exc:
        raise ValueError(f'loco_servo.{key} out of range') from exc


def _fields(drive: dict) -> dict:
    # 上限取自同一台车的 base_drive，未覆盖时沿用它的默认值。
    linear = _positive('max_linear_speed_mps', drive.get('max_linear_speed_mps', DEFAULT_LINEAR))
    angular = _positive('max_angular_speed_rad_s', drive.get('max_angular_speed_rad_s', 1.0))
    fields = {
        'dry_run': {'title': '空跑模式 (dry_run)', 'type': 'boolean', 'default': True,
                    'description': '开启后仅校验和预览。关闭后仍需在 resume 中确认实控。'},
        'rotate_only': {'title': '仅转向模式 (rotate_only)', 'type': 'boolean', 'default': False,
                        'description': '开启后将前后和横移速度清零，保留转向。'},
        'speed_preset': {'title': '平移速度档位 (speed_preset)',
            'type': 'string', 'enum': [*PRESETS, 'custom'], 'default': 'normal',
            'description': 'slow 0.15、normal 0.30、fast 0.50 m/s，'
                           f'custom 自定义。所有档位均不超过本车 {linear:g} m/s。'},
        'max_linear_speed_mps': {'title': '自定义合速度上限 (max_linear_speed_mps)',
            'type': 'number', 'default': linear, 'exclusiveMinimum': 0, 'maximum': linear,
            'x-show-when': {'speed_preset': 'custom'},
            'description': f'自定义平移合速度上限（m/s），大于 0 且不超过 {linear:g}。'},
        'max_vy': {'title': '横移速度上限 (max_vy)', 'type': 'number', 'default': linear, 'minimum': 0, 'maximum': linear,
                   'description': f'范围 0–{linear:g} m/s，实际值受档位限制。填 0 禁用横移。'},
        'wz_limit': {'title': '转向角速度上限 (wz_limit)', 'type': 'number', 'default': angular, 'exclusiveMinimum': 0, 'maximum': angular,
                     'description': f'转向上限（rad/s），大于 0 且不超过 {angular:g}。'},
        'linear_acceleration': {'title': '平移加速度 (linear_acceleration)', 'type': 'number', 'default': 0.3, 'exclusiveMinimum': 0,
                                'description': '标称平移加速度（m/s²）。每轴步长至少容纳该轴实测最小速度。'},
        'angular_acceleration': {'title': '转向角加速度 (angular_acceleration)', 'type': 'number', 'default': 0.6, 'exclusiveMinimum': 0,
                                 'description': '标称角加速度（rad/s²）。步长至少容纳两种转向的实测最小转速。'},
    }
    for key, title, unit, cap in (
        ('min_vx', '最小前后速度', 'm/s', linear),
        ('min_vy', '最小横移速度', 'm/s', linear),
        ('min_wz', '最小原地转速', 'rad/s', angular),
        ('min_wz_moving', '最小行进转速', 'rad/s', angular),
    ):
        fields[key] = {'type': 'number', 'default': 0., 'minimum': 0., 'maximum': cap,
                       'title': f'{title} ({key})',
                       'description': f'实测值（{unit}），供 Navi 规划使用。未测保持 0。'}
    fields.update({
        'footprint_half_width': {
            'title': '导航姿态半宽 (footprint_half_width)', 'type': 'number',
            'minimum': 0., 'default': 0.35,
            'description': '单位 m。默认按 Navi 估算为 0.35，余量由 Navi 另加。'
                           '实测取中心线到左右最外缘的较大值，含双臂和载荷。填 0 不声明。'},
        'turn_radius_m': {
            'title': '原地旋转包络半径 (turn_radius_m)', 'type': 'number',
            'minimum': 0., 'default': 0.,
            'description': '单位 m。旋转中心至最远外缘，不能小于半宽。未知填 0。'},
        'footprint_source': {
            'title': '车身尺寸来源 (footprint_source)', 'type': 'string',
            'enum': ['estimate', 'vendor-spec', 'measured'], 'default': 'estimate',
            'description': '估计用 estimate，厂商规格用 vendor-spec。所有已填尺寸均实测才选 measured。'},
    })
    return fields


def _linear_limit(settings, drive):
    preset = PRESETS.get(settings['speed_preset'], settings['max_linear_speed_mps'])
    return min(preset, drive.get('max_linear_speed_mps', DEFAULT_LINEAR))


def configure(current: dict, changes: dict, drive: dict) -> dict:
    """先完整校验，调用方再一次替换生效配置。"""
    fields = _fields(drive)
    updated = {**current, **changes}
    unknown = updated.keys() - fields.keys() - {'_tool_name', 'instance_id'}
    if unknown:
        raise ValueError(f'unknown loco_servo setting: {", ".join(sorted(map(str, unknown)))}')
    settings = {}
    for key, spec in fields.items():
        value = updated.get(key, spec['default'])
        if spec['type'] == 'number':
            if 'minimum' in spec and type(value) in (float, int) and value == 0:
                value = 0.
            else:
                value = _positive(key, value, spec.get('maximum'))
        elif spec['type'] == 'boolean':
            if type(value) is not bool:
                raise ValueError(f'loco_servo.{key} must be boolean')
        elif not isinstance(value, str) or value not in spec['enum']:
            raise ValueError(f'invalid loco_servo.{key}')
        settings[key] = value
    vx = _linear_limit(settings, drive)
    for key, cap in (('min_vx', vx), ('min_vy', min(vx, settings['max_vy'])),
                     ('min_wz', settings['wz_limit']), ('min_wz_moving', settings['wz_limit'])):
        if settings[key] > cap:
            raise ValueError(f'{key} exceeds effective limit {cap:g}')
    # 只有来源的旧配置沿用“不声明”。单独修改来源也不能把默认估值改标为实测。
    if 'footprint_half_width' not in changes and settings['footprint_source'] != 'estimate':
        if 'footprint_half_width' not in current:
            settings['footprint_half_width'] = 0.
        elif (current['footprint_half_width'] == fields['footprint_half_width']['default']
              and current.get('footprint_source', 'estimate') == 'estimate'):
            raise ValueError('supply footprint_half_width when changing the default estimate source')
    width, radius = settings['footprint_half_width'], settings['turn_radius_m']
    if radius and (not width or radius < width):
        raise ValueError('turn_radius_m requires footprint_half_width > 0 and must be >= half width')
    return settings


def defaults(config: dict, drive: dict) -> dict:
    # 插件开关和频率由部署决定，不进入画布的可写配置。
    params = {k: v for k, v in config.items() if k not in ('enabled', 'expected_hz')}
    return configure({}, params, drive)


def step_limits(settings, hz, dx=0., dy=0.):
    """声明用整周期。运行时把同一平移预算投影到两轴，实际限步由 ControlSink 完成。"""
    linear = _positive('linear_step', settings['linear_acceleration'] / hz)
    turn = _positive('angular_step', settings['angular_acceleration'] / hz)
    sx = sy = linear
    if dx and dy:
        length = math.hypot(dx, dy)
        sx, sy = linear * (abs(dx) / length), linear * (abs(dy) / length)
    return (max(sx, settings['min_vx']), max(sy, settings['min_vy']),
            1e-6, 1e-6, 1e-6, max(turn, settings['min_wz'], settings['min_wz_moving']))


def descriptor(settings: dict, drive: dict, hz: float) -> dict:
    hz = _positive('expected_hz', hz, 20)
    settings = configure({}, settings, drive)
    vx = _linear_limit(settings, drive)
    raw = base_descriptor({'expected_hz': hz}, {
        'max_linear_speed_mps': vx, 'max_angular_speed_rad_s': settings['wz_limit']})
    limits = raw['limits']
    vy = min(vx, settings['max_vy'])
    limits['lower'][1], limits['upper'][1] = -vy, vy
    # 只声明本车已有实测值。执行端不强行放大小指令，避免覆盖 Navi 的刹停意图。
    floors = [settings['min_vx'], settings['min_vy'], 0., 0., 0., settings['min_wz']]
    if any(floors) or settings['min_wz_moving']:
        limits['min_magnitude'] = floors
        limits['min_magnitude_moving'] = [*floors[:5], settings['min_wz_moving']]
    if settings['footprint_half_width']:
        raw['footprint'] = {'half_width': settings['footprint_half_width'],
                            'source': settings['footprint_source']}
        if settings['turn_radius_m']:
            raw['footprint']['turn_radius_m'] = settings['turn_radius_m']
    limits['max_delta_per_step'] = list(step_limits(settings, hz))
    # Navi 以两帧为有效期，低频时也不超过接收看门狗。
    raw['rate']['max_command_ttl_ms'] = raw['rate']['watchdog_ms']
    raw['description'] = ('启用轴超限拒绝整帧。平移合速度上限等于 vx 上限，'
                          '轴内斜向目标超出合速度时按比例缩放。')
    # 只转模式仍是底盘。Navi 会按物理轴限区分底盘与云台。
    raw.update(dry_run=settings['dry_run'], rotate_only=settings['rotate_only'])
    parse_descriptor(raw)
    return raw


def definition(settings: dict, drive: dict, raw: dict) -> dict:
    fields = _fields(drive)
    # 动作参数不继承配置表单默认值，以免覆盖已保存的设置。
    props = {k: {p: v for p, v in field.items() if p != 'default'} for k, field in fields.items()}
    # 画布执行会连隐藏下拉框的首项一起发出，档位下拉仅放在配置表单。
    for key in ('speed_preset', 'footprint_source'):
        field = props[key]
        field['oneOf'] = [{'const': item} for item in field.pop('enum')]
    props['speed_preset']['description'] = '可选填 slow、normal、fast 或 custom。留空沿用已配置档位。'
    props['rotate_only']['description'] = '仅转向填 true，恢复平移填 false。留空沿用配置。'
    props['input_topic'] = {'type': 'string', 'description': f'绝对 ROS 话题，默认 {DEFAULT_TOPIC}。'}
    props['confirm_motion'] = {
        'type': 'boolean',
        'description': '实控前确认场地安全且备好急停，本次填 true。空跑无需填写。'}
    schema = action_schema({
        'start': (['input_topic', *fields], '按画布连线启动空跑或等待本次实控确认。'),
        'stop': ([], '停止订阅，实控停车确认后释放底盘。'),
        'pause': ([], '暂停速度流并确认停车，也可取消待确认状态。'),
        'resume': (['confirm_motion', *RESUME_TUNING], '可调档位、转向限速与仅转向。实控须确认，空跑无需填写。'),
        'info': ([], '查看控制接口、速度、时效、底盘回执和里程计反馈。'),
        'config': (list(fields), '支持运行中调参，先清零再接受新帧。实控放宽限制须重新确认，Navi 重启后读取新能力。'),
    }, props)
    schema.update({'x-resource': ['base'], 'x-is-dangerous': True, 'x-hooks': {
        'on_interrupt_motion': {'action': 'pause'}, 'on_interrupt_all': {'action': 'pause'}}})
    result = tool('loco_servo', 'actuator',
                  'Y1 底盘连续速度控制。接收 Navi 速度流，执行前后、横移和转向，默认空跑。',
                  schema, topic_in=[{'format': 'control/velocity', 'topic': DEFAULT_TOPIC,
                                     'desc': 'motus.control/1 twist [vx,vy,vz,wx,wy,wz]'}])
    for key, field in fields.items():
        field.update(scope='shared', default=settings[key])
    result.update(control_interface=deepcopy(raw), configSchema={'type': 'object', 'properties': fields})
    return result
