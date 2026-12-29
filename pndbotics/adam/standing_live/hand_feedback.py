"""Read-only 12-channel hand telemetry. Never infer motor units from ROS values."""
import time
from .transition import MAX_AGE


def add_readers(sensors):
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from cyclonedds.qos import Qos, Policy
    from pndbotics_sdk_py.idl.pnd_adam.msg.dds_ import HandCmd_, HandState_
    qos = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(16))
    return {key: DataReader(sensors.participant, Topic(sensors.participant, topic, typ), qos)
            for key, topic, typ in [('existing_cmd', 'rt/handcmd', HandCmd_),
                                    ('lowstate', 'rt/handstate', HandState_)]}


def read_hands(readers, cache, emit):
    for key, reader in readers.items():
        for msg in reader.take(16):
            meta = msg.sample_info
            if not meta.valid_data:
                continue
            old = cache.get(key)
            if old and old['source'] != meta.publication_handle:
                raise ValueError('hand writer changed: ' + key)
            if old and meta.source_timestamp < old['source_ns']:
                raise ValueError('hand source time regressed: ' + key)
            positions = list(msg.position)
            if len(positions) != 12:
                raise ValueError('expected 12 raw hand positions')
            changed = old is not None and old['position'] != positions
            if old and meta.source_timestamp == old['source_ns'] and not changed:
                continue
            row = dict(position=positions, source=meta.publication_handle,
                       source_ns=meta.source_timestamp, received=time.monotonic(),
                       changes=(old['changes'] if old else 0) + int(changed))
            cache[key] = row
            if old is None or changed:
                emit('hand_update', stream=key, data=row)


def require_hand_data(pair, anchor=None):
    now_ns = time.time_ns()
    for tag, data in pair.streams():
        h = data.get('hand')
        if not h or not 0 <= (now_ns - h['source_ns']) / 1e9 <= MAX_AGE:
            raise ValueError(f'{tag} 缺少新鲜手部数据，不能判断接入影响')
    if anchor is not None:
        check_hand_target(pair, anchor)


def check_hand_target(pair, anchor):
    if not pair.cmd.get("hand") or not anchor.cmd.get("hand"):
        raise ValueError("无法对比接入前后手部目标")
    a, b = anchor.cmd['hand'], pair.cmd['hand']
    if a['source'] != b['source'] or a['changes'] != b['changes'] or a['position'] != b['position']:
        raise ValueError(f"厂商 HandCmd 发生变化，本次停止。原值 {a['position']}，当前 {b['position']}")
