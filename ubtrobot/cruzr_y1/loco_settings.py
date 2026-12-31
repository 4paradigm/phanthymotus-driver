"""Y1 连续速度卡的画布参数、Navi 协商和工具定义。"""
from copy import deepcopy
import math

from base_geometry import BASE_HALF_LENGTH, BASE_HALF_WIDTH, DEFAULT_FOOTPRINT_HALF_WIDTH
from common.control import parse_descriptor
from common.vendor_runtime import action_schema, tool


PRESETS = {'slow': 0.15, 'normal': 0.30, 'fast': 0.50}
# Older base_servo-only deployments can omit either base_drive cap. Keep the
# original per-axis fallback even when constructing the plugin outside build_plugins.
LEGACY_LINEAR_CAP = 0.1
LEGACY_ANGULAR_CAP = 0.2


def _positive(key, value, maximum=None):
    if type(value) not in (float, int) or not 0 < value < math.inf:
        raise ValueError(f'base_servo.{key} must be a positive finite number')
    if maximum is not None and value > maximum:
        raise ValueError(f'base_servo.{key} exceeds {maximum:g}')
    try:
        return float(value)
    except OverflowError as exc:
        raise ValueError(f'base_servo.{key} out of range') from exc


def _fields(drive: dict) -> dict:
    linear = _positive('max_linear_speed_mps', drive.get('max_linear_speed_mps', LEGACY_LINEAR_CAP))
    angular = _positive('max_angular_speed_rad_s', drive.get('max_angular_speed_rad_s', LEGACY_ANGULAR_CAP))
    fields = {
        'dry_run': {'title': '空跑模式 (dry_run)', 'type': 'boolean', 'default': True,
                    'description': '开启后仅校验和预览。关闭后默认等待 resume，也可勾选下方自动切换。'},
        'auto_arm_on_start': {
            'title': '启动智能控制时自动切换自主模式', 'type': 'boolean', 'default': False,
            'description': '关闭空跑且画布已连线时，启动项目会申请底盘实控。驻车时发一次零速切换，自主后可立即响应速度。'
                           'Core 自动恢复项目也会触发，请先关闭开机自启。暂停后仍需执行 resume。'},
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
                   'description': f'范围 0–{linear:g} m/s，实际值受档位限制。填 0 禁用横移。'
                                  '按加速度限幅后横移仍超限时，拒绝整帧，不延长上一条指令的有效期。'},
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
        'footprint_half_length': {
            'title': '导航姿态半长 (footprint_half_length)', 'type': 'number',
            'minimum': 0., 'default': BASE_HALF_LENGTH,
            'description': '单位 m。取底盘中心到前后最外缘的较大值，裸底盘为 0.35。'
                           '旧配置填 0 时由 Navi 按半宽推算，半宽须至少为 0.35。'},
        'footprint_half_width': {
            'title': '导航姿态半宽 (footprint_half_width)', 'type': 'number',
            'minimum': 0., 'default': DEFAULT_FOOTPRINT_HALF_WIDTH,
            'description': '单位 m。默认估计 0.35。裸底盘半宽 0.30，导航姿态需计入双臂、附件和载荷，'
                           '取中心线到左右最外缘的较大值。填 0 省略整个车身声明。'},
        'turn_radius_m': {
            'title': '原地旋转包络半径 (turn_radius_m)', 'type': 'number',
            'minimum': 0., 'default': 0.,
            'description': '单位 m。默认 0 由 Navi 按长宽推算。显式填写需覆盖裸底盘对角线的一半和整机旋转外缘。'},
        'footprint_source': {
            'title': '车身尺寸来源 (footprint_source)', 'type': 'string',
            'enum': ['estimate', 'vendor-spec', 'measured'], 'default': 'estimate',
            'description': '估计用 estimate，厂商规格用 vendor-spec。所有已填尺寸均实测才选 measured。'},
    })
    return fields


def _linear_limit(settings, drive):
    preset = PRESETS.get(settings['speed_preset'], settings['max_linear_speed_mps'])
    return min(preset, drive.get('max_linear_speed_mps', LEGACY_LINEAR_CAP))


def configure(current: dict, changes: dict, drive: dict) -> dict:
    """先完整校验，调用方再一次替换生效配置。"""
    fields = _fields(drive)
    updated = {**current, **changes}
    unknown = updated.keys() - fields.keys() - {'_tool_name', 'instance_id'}
    if unknown:
        raise ValueError(f'unknown base_servo setting: {", ".join(sorted(map(str, unknown)))}')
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
                raise ValueError(f'base_servo.{key} must be boolean')
        elif not isinstance(value, str) or value not in spec['enum']:
            raise ValueError(f'invalid base_servo.{key}')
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
    length = settings['footprint_half_length']
    # 旧卡只传半宽，Navi 等效采用同一半长。保留更长的旧包络，也不把新增默认值标成实测。
    if ('footprint_half_length' not in changes and length == BASE_HALF_LENGTH
            and current.get('footprint_source', 'estimate') == 'estimate'
            and (settings['footprint_source'] != 'estimate'
                 or ('footprint_half_width' in changes and width > length))):
        length = settings['footprint_half_length'] = 0.
    if 0 < width < BASE_HALF_WIDTH:
        raise ValueError('footprint_half_width must cover the Y1 base (>= 0.30 m) or be 0')
    if width and (length or width) < BASE_HALF_LENGTH:
        raise ValueError('supply footprint_half_length >= 0.35 m to cover the Y1 base')
    minimum_radius = max(width, length, math.hypot(BASE_HALF_LENGTH, BASE_HALF_WIDTH))
    if radius and (not width or radius < minimum_radius):
        raise ValueError('turn_radius_m requires footprint_half_width > 0 and must cover the base and both half extents')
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
    vy = min(vx, settings['max_vy'])
    wz = settings['wz_limit']
    limits = {
        'lower': [-vx, -vy, 0, 0, 0, -wz], 'upper': [vx, vy, 0, 0, 0, wz],
        'max_delta_per_step': list(step_limits(settings, hz)), 'zero_immediate': True,
    }
    raw = {
        'control_interface': 'motus.control/1', 'mode': 'twist', 'dof': 6,
        'joint_names': ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'], 'frame': 'base_link',
        'units': {'linear': 'm/s', 'angular': 'rad/s', 'time': 's'}, 'force_torque': None,
        'limits': limits,
        'groups': [{'name': 'base', 'offset': 0, 'count': 6, 'unit': 'm/s', 'resource': 'base'}],
        'rate': {'max_hz': 20., 'expected_hz': hz, 'watchdog_ms': 300, 'max_obs_age_ms': 500},
    }
    # 只声明本车已有实测值。执行端不强行放大小指令，避免覆盖 Navi 的刹停意图。
    floors = [settings['min_vx'], settings['min_vy'], 0., 0., 0., settings['min_wz']]
    if any(floors) or settings['min_wz_moving']:
        limits['min_magnitude'] = floors
        limits['min_magnitude_moving'] = [*floors[:5], settings['min_wz_moving']]
    if settings['footprint_half_width']:
        raw['footprint'] = {'half_width': settings['footprint_half_width'],
                            'source': settings['footprint_source']}
        if settings['footprint_half_length']:
            raw['footprint']['half_length'] = settings['footprint_half_length']
        if settings['turn_radius_m']:
            raw['footprint']['turn_radius_m'] = settings['turn_radius_m']
    # Navi 以两帧为有效期，低频时也不超过接收看门狗。
    raw['rate']['max_command_ttl_ms'] = raw['rate']['watchdog_ms']
    raw['description'] = ('平移合速度超过 vx 上限时按比例缩放。ControlSink 先限步，'
                          '再检查各轴上限，限步后仍超限则拒绝整帧。')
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
    # Canvas metadata stays out of the action form and the saved settings.
    props['input_topic'] = {'type': 'string',
                            'description': '启动时必须连接一路 control/velocity 速度源。resume 时须与 start 的话题一致。'}
    props['instance_id'] = {'type': 'string',
                            'description': '画布在 start 时提供的实例 ID。实控 resume 若随附此 ID，将核对当前实例。'}
    schema = action_schema({
        'start': (['input_topic', *(k for k in fields if k != 'auto_arm_on_start')],
                  '按齿轮设置启动。已启用自动切换的实控画布会在启动时申请底盘控制权。'),
        'stop': ([], '停止订阅，实控停车确认后释放底盘。'),
        'pause': ([], '暂停速度流并确认停车，也可取消待确认状态。'),
        'resume': ([], '暂停或停止导航并停稳后，由操作者执行。画布自动附带 input_topic，实例和连线信息不能验证操作者身份。'
                       '关闭空跑时，执行即申请实控。若底盘处于驻车，将以一次零速请求切换到自主模式。'
                       '确认已静止且处于自主模式后才接收新指令。'),
        'info': ([], '查看控制接口、速度、时效、底盘回执和里程计反馈。'),
        'config': (list(fields), '支持运行中调参，先清零再接受新帧。实控放宽限制须重新确认，Navi 重启后读取新能力。'),
    }, props)
    schema.update({'x-resource': ['base'], 'x-is-dangerous': True, 'x-hooks': {
        'on_interrupt_motion': {'action': 'pause'}, 'on_interrupt_all': {'action': 'pause'}}})
    result = tool('base_servo', 'actuator',
                  'Y1 底盘连续速度控制。接收 Navi 速度流，执行前后、横移和转向，默认空跑。',
                  schema, topic_in=[{'format': 'control/velocity',
                                     'desc': 'motus.control/1 twist [vx,vy,vz,wx,wy,wz]'}])
    for key, field in fields.items():
        field.update(scope='shared', default=settings[key])
    result.update(control_interface=deepcopy(raw), configSchema={'type': 'object', 'properties': fields})
    return result
