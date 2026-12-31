"""从 Y1 base_servo.info 稳态片段估算双向最小有效速度。只读本地 JSON。"""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

AXES = ('vx', 'vy', 'wz')
UNITS = {'linear': 'm/s', 'angular': 'rad/s'}
PARAMS = ('min_vx', 'min_vy', 'min_wz', 'min_wz_moving')


def _check(ok, why):
    if not ok:
        raise ValueError(why)


def _number(value):
    _check(type(value) in (float, int) and -math.inf < value < math.inf, '需要有限数值')
    return float(value)


def _limits(info):
    limits = tuple(_number(info[k]) for k in ('vx_limit', 'vy_limit', 'wz_limit'))
    _check(min(limits) > 0 and limits[1] <= limits[0], '须有可用的前后、横移和转向上限')
    return limits


def _command(info, receipt, limits):
    drive = info['last_drive']
    cmd = info['last_command']
    _check(drive['accepted'] is True and cmd['verdict'] == 'validated'
           and type(drive['seq']) is int and drive['seq'] == cmd['seq']
           and _number(info['lease_remaining_ms']) > 0, '缺少匹配的新鲜指令和接受回执')
    sent, returned, expires = (_number(drive[k]) for k in
                               ('stamp_ms', 'returned_ms', 'expires_wall_ms'))
    _check(0 < sent <= returned < expires and abs(receipt - returned) <= 150
           and receipt < expires, '回执或反馈时间异常')
    values = tuple(map(_number, drive['values']))
    _check(len(values) == 6 and not any(values[2:5])
           and tuple(map(_number, info['output'])) == values,
           '输出与回执不符或存在无效轴')
    x, y, *_, w = values
    _check(math.hypot(x, y) <= limits[0] and abs(y) <= limits[1] and abs(w) <= limits[2],
           '输出超过当前速度上限')
    _check(not (x and y) and any(values), '需要单轴平移、原地转向或沿一个平移轴转向')
    return (x, y, w), drive['seq'], returned


def _window(rows, baseline, owner, topic, limits, previous):
    _check(isinstance(rows, list) and rows, '空片段')
    target, start, latest_seq, last_ack = None, None, -1, 0
    samples, verified = [], True
    for row in rows:
        _check(row['dry_run'] is False and row['armed'] is True and row['state'] == 'ready'
               and row['owner'] == owner and not row.get('error'), '不是健康的实控记录')
        _check(row['odom_topic'] == topic and _limits(row) == limits, '里程计话题或限速发生变化')
        m = row['measured']
        _check(m['units'] == UNITS and type(m['clock_verified']) is bool, '里程计单位或时钟信息无效')
        verified &= m['clock_verified']
        stamp, receipt = _number(m['stamp_ms']), _number(m['received_ms'])
        _check(stamp > previous[0] and receipt > previous[1] and -50 <= receipt - stamp <= 500,
               '里程计重复、倒序或过期')
        if start is None:
            start = receipt
        else:
            _check(receipt - previous[1] <= 250, '片段内反馈中断')
        previous = stamp, receipt
        measured = tuple(_number(m[k]) for k in AXES)
        if baseline:
            _check(tuple(map(_number, row['output'])) == (0,) * 6 and
                   (row['last_drive'] is None or row['stop_confirmed'] is True), '静止基线没有确认停稳')
        else:
            current, seq, ack = _command(row, receipt, limits)
            _check(target in (None, current), '片段内速度变化，请去掉爬升段')
            _check(seq > latest_seq and ack > last_ack and (not last_ack or ack - last_ack <= 250),
                   '指令中断、重复或倒序，保活不能算作新帧')
            target, latest_seq, last_ack = current, seq, ack
        # 两个接收时间均来自驱动主机。跳过开头，避免把上一段的滞后反馈当作稳态。
        if baseline or receipt - start >= 500:
            samples.append((receipt, measured))
    _check(len(samples) >= 5 and samples[-1][0] - samples[0][0] >= 400, '稳态样本不足')
    return target, list(zip(*(s for _, s in samples))), previous, verified


def _response(values, target, noise):
    _check(abs(target) > noise, '指令小于或等于静止噪声门槛')
    if max(map(abs, values)) <= noise:
        return False
    ratios = [v / target for v in values]
    _check(min(ratios) >= .5 and max(ratios) <= 1.5 and max(ratios) - min(ratios) <= .4
           and min(map(abs, values)) > noise, '方向错误、速度不稳定或信号不足')
    return True


def _estimate(capture):
    stationary, trials = capture['stationary'], capture['trials']
    _check(isinstance(stationary, list) and stationary and isinstance(trials, list), '缺少基线或试验记录')
    # Accept historical recordings as a whole, never mix owners in a trial.
    owner = stationary[0]['owner']
    _check(owner in ('cruzr_servo', 'cruzr_loco_servo'), '未知底盘控制者')
    topic, limits = stationary[0]['odom_topic'], _limits(stationary[0])
    _check(isinstance(topic, str) and topic.startswith('/'), '里程计话题无效')
    _, still, previous, verified = _window(stationary, True, owner, topic, limits, (0, 0))
    noise = [3 * max(map(abs, axis)) for axis in still]
    results = {key: defaultdict(list) for key in PARAMS}
    base = None
    for index, trial in enumerate(trials, 1):
        try:
            target, measured, previous, clock = _window(trial, False, owner, topic, limits, previous)
            verified &= clock
            x, y, w = target
            axis = 2 if w else 1 if y else 0
            name = PARAMS[axis]
            if w and (x or y):
                name = 'min_wz_moving'
                _check(base in (None, (x, y)), '行进转向的平移条件不一致')
                base = x, y
            for j, value in enumerate(target):
                if not value:
                    _check(max(map(abs, measured[j])) <= max(noise[j], .01 * limits[j]),
                           '未指令的轴出现运动')
                elif j != axis:
                    _check(_response(measured[j], value, noise[j]), '行进转向时未测到稳定平移')
            results[name][target[axis]].append(_response(measured[axis], target[axis], noise[axis]))
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            raise ValueError(f'第 {index} 段无效，{exc}') from exc

    candidates, evidence = {}, {}
    for key, levels in results.items():
        _check(all(len(v) >= 2 and len(set(v)) == 1 for v in levels.values()),
               f'{key} 同一方向和速度缺少重复试验或结果不一致')
        floors = []
        for sign in (-1, 1):
            hits = sorted((abs(k), v[0]) for k, v in levels.items() if k * sign > 0)
            _check(hits and not hits[0][1] and hits[-1][1] and
                   [ok for _, ok in hits] == sorted(ok for _, ok in hits),
                   f'{key} 方向 {sign:+d} 需要从无响应到稳定响应的记录')
            floors.append(next(speed for speed, ok in hits if ok))
        # Navi 每个轴只接受一个绝对值，选择双向都实际验证过的最小共同档位。
        common = [k for k in levels if k >= max(floors) and -k in levels]
        _check(common, f'{key} 缺少双向均稳定的同档数据')
        candidates[key] = min(common)
        evidence[key] = [{'command': k, 'stable': v[0], 'trials': len(v)}
                         for k, v in sorted(levels.items())]
    return {'candidates': candidates, 'units': UNITS, 'evidence': evidence,
            'noise_threshold': dict(zip(AXES, noise)), 'moving_vx_vy': base,
            'clock_verified': verified, 'odom_topic': topic,
            'note': '仅供人工复核，未写入配置。' + ('' if verified else '源时钟未验证，仅比较本机收发窗口。')}


def estimate(capture):
    try:
        return _estimate(capture)
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f'记录字段缺失或类型错误，{exc}') from exc


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help='本地 JSON 文件，格式见 LOCO_CALIBRATION.md')
    args = parser.parse_args()
    try:
        report = estimate(json.loads(args.capture.read_text(encoding='utf-8')))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
