"""Multi-instance Y1 camera card; instances share physical stream ownership."""
from contextlib import contextmanager
import re
import threading
from device import CameraPlugin, DepthCameraPlugin, camera_declarations
from factory_ros import RECORD_COLOR
from common.vendor_runtime import tool, action_schema

DEVICES = {
    'camera-head-rgbd': ('头部 RGB-D', ('rgb','depth'), None),
    'camera-left-arm-rgbd': ('左腕 RGB-D', ('rgb','depth'), None),
    'camera-right-arm-rgbd': ('右腕 RGB-D', ('rgb','depth'), None),
}
FORMATS = {'rgb':'image/jpeg', 'depth':'image/depth-zlib'}
LOCATIONS = {
    'camera-head-rgbd':'head',
    'camera-left-arm-rgbd':'left_wrist',
    'camera-right-arm-rgbd':'right_wrist',
    'camera-chassis-front-stereo':'front',
    'camera-chassis-rear-stereo':'rear',
    'camera-chassis-left-tof':'tof',
    'camera-chassis-right-tof':'tof',
}


class SharedStreams:
    def __init__(self, worker):
        self.worker, self.lock, self.streams = worker, threading.RLock(), {}
        self.stream_locks = {}

    def handle(self, instance, config):
        return StreamHandle(self, instance, config)

    def stream_lock(self, key):
        # Registry lock protects only lock creation, never remote I/O. Retain
        # locks across release/restart so old and new owners cannot overlap.
        with self.lock:
            return self.stream_locks.setdefault(key, threading.RLock())


class StreamHandle:
    def __init__(self, shared, instance, config):
        self.shared, self.instance, self.config = shared, instance, config
        self.key = (config['device_path'], config['channel'])
        self.lock = shared.stream_lock(self.key)
        self.closed = False

    def call(self, method, **params):
        if method == 'camera.start':
            with self.lock:
                if self.closed:
                    raise RuntimeError('camera_instance_stopped')
                entry = self.shared.streams.get(self.key)
                if entry is None:
                    reply = self.shared.worker.call(method, **params)
                    entry = {'reply':reply, 'owners':set()}
                    self.shared.streams[self.key] = entry
                entry['owners'].add(self.instance)
                return entry['reply']
        if method == 'camera.stop_streams':
            return self.close()
        return self.shared.worker.call(method, **params)

    def close(self, *, final=False):
        with self.lock:
            self.closed = True
            entry = self.shared.streams.get(self.key)
            if entry and self.instance in entry['owners']:
                if entry['owners'] == {self.instance}:
                    try:
                        self.shared.worker.call('camera.stop_streams', camera_id=self.key[0], streams=entry['reply']['streams'])
                    except Exception:
                        # A temporary owner cannot retry after its context exits.
                        # The next start must re-admit the (idempotent) reader.
                        if final:
                            del self.shared.streams[self.key]
                        raise
                    del self.shared.streams[self.key]
                else:
                    entry['owners'].remove(self.instance)
            return {'accepted':True}


STEREO_DEVICES = {
    'camera-chassis-front-stereo': ('底盘前双目', ('rgb',), None),
    'camera-chassis-rear-stereo': ('底盘后双目', ('rgb',), None),
}


class CameraCard:
    SERIALIZE_INSTANCE_LIFECYCLE = True
    NAME = 'camera'
    DESCRIPTION = ('Y1 头部和双腕 RGB-D 相机。各实例独立启停，可选择彩色或深度通道。'
                   '启动时最多等待 1.5 秒获取标定参数。期间对同一实例发出的停止请求会等到启动结束后执行。')
    DEVICES = DEVICES
    VIEWPOINT = None
    AUTO_CHANNEL = False

    def __init__(self, config, namespace, worker, ros2):
        self.config, self.namespace, self.ros2 = config, namespace, ros2
        self.shared, self.lock = SharedStreams(worker), threading.RLock()
        self.nodes, self.configs = {}, {}
        self.config_errors = {}

    def get_tool(self):
        out = tool(self.NAME, 'sensor', self.DESCRIPTION,
                   action_schema({'config': (['instance_id','device_path','channel'], '配置实例，不启动采集。'),
                                  'start': (['instance_id'], '启动所选流。'), 'stop': (['instance_id'], '停止实例；空实例表示全部。'),
                                  'info': (['instance_id'], '读取实例配置与真实采集状态。')},
                                 {'instance_id':{'type':'string','description':'实例 ID，1–128 字符；首字符字母或下划线，后续可含数字、下划线、连字符；stop 留空停止全部。'}, 'device_path':{'type':'string','enum':list(self.DEVICES),'description':'设备标识，仅可选择 available_devices 列出的设备。'},
                                  'channel':{'type':'string','enum':['rgb','depth'],'description':'rgb 或 depth；须属于该设备支持的 channels。'}}),
                   topic_out=[{'format':'image/jpeg'}])
        out.update(multiInstance=True, configSchema={'type':'object','properties':{
            'device_path':{'type':'string','description':'选择列出的 Y1 原厂相机设备。','scope':'instance','default':'camera-head-rgbd',
                           'oneOf':[{'const':key,'title':value[0]} for key,value in self.DEVICES.items()]},
            'channel':{'type':'string','description':'rgb 彩色或 depth 深度。','scope':'instance','enum':['rgb','depth'],'default':'rgb'}}})
        if self.AUTO_CHANNEL:
            for schema_name in ('inputSchema','configSchema'):
                out[schema_name]['properties'].pop('channel',None)
            out['inputSchema']['x-action-params']['config']['params']=['instance_id','device_path']
            out['configSchema']['properties']['device_path']['default']=next(iter(self.DEVICES))
        return out

    def start(self):
        return {'state':'idle'}

    def _topic(self, cfg):
        location = LOCATIONS[cfg['device_path']]
        return f"/{self.namespace}/{self.NAME}/{location}/{cfg['channel']}"

    def rgb_source(self, location):
        """Pin a capture to the current RGB producer, never a replacement stream."""
        with self.lock:
            for ident, (node, _) in self.nodes.items():
                cfg = self.configs[ident]
                if cfg['channel'] == 'rgb' and LOCATIONS[cfg['device_path']] == location:
                    return node
        return None

    @contextmanager
    def temporary_rgb(self, location, *, recording=False):
        """Acquire only the selected RGB stream, without a canvas instance or DDS output."""
        device = next(d for d in DEVICES if LOCATIONS[d] == location)
        channel = RECORD_COLOR if recording else 'rgb'
        handle = self.shared.handle(object(), {'device_path': device, 'channel': channel})
        node = CameraPlugin({'camera_id': device, 'name': 'capture_' + location,
                             'capture_only': True, 'stream_type': RECORD_COLOR if recording else 'color'},
                            self.namespace, handle, None)
        try:
            node.start()
            yield node
        finally:
            try:
                node.stop()
            finally:
                handle.close(final=True)

    def _info(self, ident):
        if ident not in self.configs:
            return {'state':'error' if ident in self.config_errors else 'idle',
                    'configured':False,'error':self.config_errors.get(ident),
                    # Canvas rebuilds ports from info(), including before it
                    # reapplies saved instance config after a driver restart.
                    # Preserve the schema port without inventing a device/topic.
                    'topic_out':[] if ident in self.config_errors else [{'format':'image/jpeg'}],
                    'active_instances':list(self.nodes),
                    'available_devices':[{'path':k,'name':v[0],'channels':list(v[1])} for k,v in self.DEVICES.items()]}
        cfg = self.configs[ident]
        state = self.nodes[ident][0]._state() if ident in self.nodes else {'state':'idle'}
        if ident in self.config_errors:
            state={**state,'acquisition_state':state['state'],'state':'error','error':self.config_errors[ident]}
        topic = self._topic(cfg)
        if ident not in self.nodes and cfg['device_path'] in DEVICES:
            # Only info() knows the configured stream. Core keys these top-level
            # declarations by the actual topic_out topic when starting VOP/Navi.
            state['camera_info'] = camera_declarations(
                topic, FORMATS[cfg['channel']], cfg['device_path'], self.NAME, {})
        return {**state, **cfg, 'configured':True, 'viewpoint':self.DEVICES[cfg['device_path']][2],
                'config_error':self.config_errors.get(ident), 'topic_out':[{'topic':topic,'format':FORMATS[cfg['channel']]}],
                'active_instances':list(self.nodes),
                'available_devices':[{'path':k,'name':v[0],'channels':list(v[1])} for k,v in self.DEVICES.items()]}

    def _stop_one(self, ident):
        if ident not in self.nodes:
            return
        node, handle = self.nodes[ident]
        if any(other != ident and entry[0] is node for other,entry in self.nodes.items()):
            del self.nodes[ident]
            return
        # Lifecycle bookkeeping is protected by self.lock, but vendor stop
        # and stream cleanup must not hold it: another physical camera instance
        # should remain responsive while this device drains.
        self.lock.release()
        try:
            node.stop()
            handle.close()  # also covers a start that was still in flight
        finally:
            self.lock.acquire()
        if node._node is not None:
            self.ros2.executor_core.remove_node(node._node)
            node._node.destroy_node()
        del self.nodes[ident]

    def stop(self):
        with self.lock:
            errors = []
            for ident in list(self.nodes):
                try: self._stop_one(ident)
                except Exception as exc: errors.append(ident+': '+str(exc))
            if errors:
                raise RuntimeError('; '.join(errors))
            return {'state':'idle'}

    def dispatch(self, action, args):
        ident = args.get('instance_id', '')
        try:
            with self.lock:
                if action == 'info':
                    return self._info(ident)
                if action == 'stop':
                    self._stop_one(ident) if ident else self.stop()
                    return self._info(ident)
                if action not in ('config','start'):
                    raise ValueError('unknown_camera_action')
                if not isinstance(ident,str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]{0,127}',ident):
                    raise ValueError('valid_instance_id_required')
                if action == 'start' and ident in self.config_errors:
                    raise ValueError('camera_config_rejected; correct config before start: '+self.config_errors[ident])
                if action == 'start' and ident not in self.configs and 'device_path' not in args:
                    raise ValueError('camera_configuration_required; select device_path before start')
                previous = self.configs.get(ident, {})
                device = args.get('device_path', previous.get('device_path', next(iter(self.DEVICES))))
                if device not in self.DEVICES:
                    raise ValueError('unknown_camera_device')
                channel = args.get('channel', previous.get('channel'))
                if self.AUTO_CHANNEL:
                    expected = self.DEVICES[device][1][0]
                    if args.get('channel') not in (None,expected):
                        raise ValueError('stereo_card_only_provides_rgb' if expected == 'rgb' else 'tof_only_provides_depth')
                    channel = expected
                if channel not in self.DEVICES[device][1]:
                    if channel is not None:
                        raise ValueError('channel_not_supported_by_camera:'+device+'; supported='+','.join(self.DEVICES[device][1]))
                    channel = self.DEVICES[device][1][0]
                cfg = {'device_path':device,'channel':channel}
                active = ident in self.nodes
                if active and cfg != previous:
                    self._stop_one(ident)
                self.configs[ident] = cfg
                self.config_errors.pop(ident,None)
                if action == 'start' or active:
                    if ident not in self.nodes:
                        # One acquisition/encoder/publisher per physical stream.
                        # Instance IDs remain lifecycle owners, not topic names.
                        existing = next((entry for other,entry in self.nodes.items()
                                         if self.configs[other] == cfg),None)
                        if existing is not None:
                            self.nodes[ident] = existing
                        else:
                            handle = self.shared.handle(ident,cfg)
                            cls = CameraPlugin if channel == 'rgb' else DepthCameraPlugin
                            node = cls({'name':self.NAME+'_'+LOCATIONS[device]+'_'+channel, 'camera_id':device,
                                        'viewpoint':self.DEVICES[device][2], 'hz':self.config.get('hz',10)},
                                       self.namespace,handle,self.ros2)
                            node._topic = self._topic(cfg)
                            self.nodes[ident] = node,handle
                    try:
                        # CameraPlugin.start performs ROS-node setup and remote
                        # stream admission. Do not serialize other instances on
                        # that potentially slow operation.
                        node = self.nodes[ident][0]
                        self.lock.release()
                        try:
                            node.start()
                            node.wait_for_calibration()
                        finally:
                            self.lock.acquire()
                        if ident not in self.nodes or self.nodes[ident][0] is not node:
                            return {'state':'error', 'error':'camera_start_superseded', 'instance_id':ident}
                    except Exception:
                        # A failed admission must not leave a ROS node or a
                        # stream running outside the lifecycle wrapper's set.
                        if ident in self.nodes and self.nodes[ident][0] is node:
                            self._stop_one(ident)
                        raise
                out = self._info(ident)
                if ident in self.nodes:
                    out['data_state'], out['state'] = out['state'], 'running'
                return out
        except Exception as exc:
            if action == 'config' and isinstance(ident,str) and ident:
                with self.lock:
                    self.config_errors[ident]=str(exc)
            return {'state':'error','error':str(exc),'instance_id':ident}


class StereoCameraCard(CameraCard):
    DEVICES = STEREO_DEVICES
    AUTO_CHANNEL = True

    def __init__(self, config, namespace, worker, ros2, side):
        if side not in ('left','right'):
            raise ValueError('stereo_side_must_be_left_or_right')
        self.NAME='camera_'+side
        self.DEVICES={key:(label,channels,side) for key,(label,channels,_) in STEREO_DEVICES.items()}
        self.DEVICES['camera-chassis-'+side+'-tof']=('底盘'+('左' if side=='left' else '右')+' ToF 深度',('depth',),None)
        self.DESCRIPTION=f'Y1 {side}侧相机：前/后双目输出该目彩色，底盘ToF输出深度；按设备自动选择通道。'
        super().__init__(config,namespace,worker,ros2)
