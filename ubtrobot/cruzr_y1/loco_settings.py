"""Y1 连续速度卡的画布参数、Navi 协商和工具定义。"""
from copy import deepcopy
import math
from typing import NamedTuple

from base_geometry import BASE_HALF_LENGTH, DEFAULT_FOOTPRINT_HALF_WIDTH
from common.control import parse_descriptor
from common.vendor_runtime import action_schema, tool


class Preset(NamedTuple):
    speed: float
    linear_acceleration: float
    angular_acceleration: float


# 030 的 normal 沿用现场配置，其余两档保留原来的加速度。
PRESETS = {
    'slow': Preset(0.15, 0.3, 0.6),
    'normal': Preset(0.30, 1.0, 1.0),
    'fast': Preset(0.50, 0.3, 0.6),
}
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


def _fields() -> dict:
    return {
        'dry_run': {'title': '空跑模式 (dry_run)', 'type': 'boolean', 'default': True,
                    'description': '开启后仅校验和预览。关闭后默认等待 resume，也可勾选下方自动切换。'},
        'auto_arm_on_start': {
            'title': '启动智能控制时自动切换自主模式', 'type': 'boolean', 'default': False,
            'description': '关闭空跑且画布已连线时，启动项目会申请底盘实控。驻车时发一次零速切换，自主后可立即响应速度。'
                           'Core 自动恢复项目也会触发，请先关闭开机自启。暂停后仍需执行 resume。'},
        'rotate_only': {'title': '仅转向模式 (rotate_only)', 'type': 'boolean', 'default': False,
                        'description': '开启后将前后和横移速度清零，保留转向。'},
        'speed_preset': {'title': '平移速度档位 (speed_preset)',
            'type': 'string', 'enum': list(PRESETS), 'default': 'normal',
            'description': 'slow 0.15、normal 0.30、fast 0.50 m/s。normal 起步较快，fast 的最高速度较高。'},
    }


GEAR_KEYS = tuple(_fields())


def _fixed_profile(preset: Preset, drive: dict) -> dict:
    # 底层驱动只能收紧上限。换档重新生成整套值，不能继承上一个档位的加速度。
    linear = min(.8, _positive('max_linear_speed_mps', drive.get('max_linear_speed_mps', LEGACY_LINEAR_CAP)))
    angular = min(1., _positive('max_angular_speed_rad_s', drive.get('max_angular_speed_rad_s', LEGACY_ANGULAR_CAP)))
    return {
        'max_linear_speed_mps': linear, 'max_vy': linear, 'wz_limit': angular,
        'linear_acceleration': preset.linear_acceleration, 'angular_acceleration': preset.angular_acceleration,
        'min_vx': 0., 'min_vy': 0., 'min_wz': 0., 'min_wz_moving': 0.,
        'footprint_half_length': BASE_HALF_LENGTH, 'footprint_half_width': DEFAULT_FOOTPRINT_HALF_WIDTH,
        'turn_radius_m': 0., 'footprint_source': 'estimate',
    }


def configure(current: dict, changes: dict, drive: dict) -> dict:
    """齿轮与 MCP 共用白名单。整批校验成功后才允许切换。"""
    fields = _fields()
    unknown = changes.keys() - fields.keys() - {'_tool_name', 'instance_id'}
    if unknown:
        raise ValueError(f'unsupported base_servo setting: {", ".join(sorted(map(str, unknown)))}')
    settings = {}
    for key, spec in fields.items():
        value = changes.get(key, current.get(key, spec['default']))
        if spec['type'] == 'boolean':
            if type(value) is not bool:
                raise ValueError(f'base_servo.{key} must be boolean')
        elif not isinstance(value, str) or value not in spec['enum']:
            raise ValueError('invalid base_servo.speed_preset, select slow, normal or fast')
        settings[key] = value
    settings.update(_fixed_profile(PRESETS[settings['speed_preset']], drive))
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
    # 不允许声明给 Navi 的限制偏离当前档位的执行值。
    expected = configure(settings, {}, drive)
    if settings != expected or any(type(settings[k]) is not type(v) for k, v in expected.items()):
        raise ValueError('base_servo settings do not match the selected preset')
    vx = min(PRESETS[settings['speed_preset']].speed, settings['max_linear_speed_mps'])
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
    # 保留估计来源，未标定旋转半径时由 Navi 使用车身尺寸推算。
    raw['footprint'] = {'half_width': settings['footprint_half_width'],
                        'half_length': settings['footprint_half_length'],
                        'source': settings['footprint_source']}
    # Navi 以两帧为有效期，低频时也不超过接收看门狗。
    raw['rate']['max_command_ttl_ms'] = raw['rate']['watchdog_ms']
    raw['description'] = ('平移合速度超过 vx 上限时按比例缩放。ControlSink 先限步，'
                          '再检查各轴上限，限步后仍超限则拒绝整帧。')
    # 只转模式仍是底盘。Navi 会按物理轴限区分底盘与云台。
    raw.update(dry_run=settings['dry_run'], rotate_only=settings['rotate_only'])
    parse_descriptor(raw)
    return raw


def definition(settings: dict, drive: dict, raw: dict) -> dict:
    fields = _fields()
    # 动作参数不继承配置表单默认值，以免覆盖已保存的设置。
    props = {k: {p: v for p, v in field.items() if p != 'default'} for k, field in fields.items()}
    # 画布执行会连隐藏下拉框的首项一起发出，档位下拉仅放在配置表单。
    field = props['speed_preset']
    field['oneOf'] = [{'const': item} for item in field.pop('enum')]
    # Canvas metadata stays out of the action form and the saved settings.
    props['input_topic'] = {'type': 'string',
                            'description': '启动时必须连接一路 control/velocity 速度源。resume 时须与 start 的话题一致。'}
    props['instance_id'] = {'type': 'string',
                            'description': '画布在 start 时提供的实例 ID。实控 resume 若随附此 ID，将核对当前实例。'}
    schema = action_schema({
        'start': (['input_topic'],
                  '按已保存的齿轮配置启动，不接受临时调参。实控下启用自动切换后，项目自动恢复也会申请底盘控制权。'),
        'stop': ([], '停止订阅，实控停车确认后释放底盘。'),
        'pause': ([], '暂停速度流并确认停车，也可取消待确认状态。'),
        'resume': ([], '暂停或停止导航并停稳后，由操作者执行。画布自动附带 input_topic，实例和连线信息不能验证操作者身份。'
                       '关闭空跑时，执行即申请实控。若底盘处于驻车，将以一次零速请求切换到自主模式。'
                       '确认已静止且处于自主模式后才接收新指令。'),
        'info': ([], '查看控制接口、速度、时效、底盘回执和里程计反馈。'),
        'config': (list(fields), '仅允许切换档位、空跑、自动切换和仅转向，变更时先清零再接受新帧。实控放宽限制须重新确认，Navi 重启后读取新能力。'),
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
