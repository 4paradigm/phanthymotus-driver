"""Y1 controlled mapping, places, relocalization and navigation in one card."""
import hmac
import threading
from cards import BuiltinSkillPlugin
from device import _finite_number, _require_confirmation, _motion_schema
from common.vendor_runtime import action_schema,tool


class LocalizationWorkflow(BuiltinSkillPlugin):
    def _instruction(self,args):
        out={}
        if any(k in args for k in ('x','y','yaw')):
            out['pose']={'position':{'x':_finite_number(args.get('x'),'x'),'y':_finite_number(args.get('y'),'y')},
                         'rotation':_finite_number(args.get('yaw'),'yaw')}
        timeout=args.get('timeout_ms',30000)
        if type(timeout) is not int or not 1000<=timeout<=120000:
            raise ValueError('timeout_ms_out_of_range')
        out['timeoutMs']=timeout
        return out


class ControlledSpatial:
    MOTION_ACTIONS = ('navigate_to_pose', 'navigate_to_tag', 'relocalize', 'start_mapping', 'stop_mapping')
    def __init__(self,config,worker,gate):
        self.worker,self.gate,self.lock=worker,gate,threading.RLock()
        self.navigation=BuiltinSkillPlugin(config,worker,'controlled_spatial','Navigation',gate=gate,
                                           allow_servo_handover=True)
        self.localization=LocalizationWorkflow(config,worker,'controlled_spatial','Localization',gate=gate)
        password=config.get('password')
        if password is not None and not isinstance(password,str):
            raise ValueError('configured_password_must_be_string')
        self._password=password if password and password.strip() else None
        self.mapping=False
        self.started=False
        self.mapping_owner='cruzr_mapping'

    def get_tool(self):
        actions={
            'start':([], '就绪，不自动建图。'), 'stop':([], '停止本卡导航；不丢弃正在采集的地图。'), 'info':([], '读取原厂状态。'),
            'start_mapping':(['map_name','password'], '建图；需操作者提供密码。'),
            'stop_mapping':([], '保存本卡创建的地图。'),
            'tag_place':(['name','description'], '将当前有效地图位姿保存为标记；建图期间须有同一建图UUID的有效定位。'),
            'untag_place':(['name','password'], '删除当前地图标记。'),
            'list_tags':([], '列出当前地图标记。'), 'list_maps':([], '列出现有地图。'),
            'delete_map':(['map_name','password'], '按唯一名称删除非活动地图。'),
            'load_map':(['map_name'], '按唯一名称选择已有地图。'),
            'navigate_to_tag':(['tag_name','speed'], '导航至当前地图标记。'),
            'navigate_to_pose':(['x','y','yaw','speed'], '导航至当前地图坐标。'),
            'stop_nav':([], '取消本卡导航或重定位。'), 'get_pose':([], '读取有效地图位姿。'),
            'get_localization_quality':([], '读取原厂定位状态。'),
            'relocalize':(['x','y','yaw','timeout_ms'], '原厂重定位，可提供初始估计。'),
            'action_status':([], '读取本卡动作终态。')}
        props={
            'map_name':{'type':'string','minLength':1,'maxLength':128,'description':'已有唯一地图名；建图时为新名称，1–128字符。'},
            'name':{'type':'string','minLength':1,'maxLength':128,'description':'标记名称，1–128字符。'},
            'description':{'type':'string','description':'标记备注，可为空。'},
            'tag_name':{'type':'string','description':'list_tags 返回的已有标记名称。'},
            'x':{'type':'number','description':'当前地图 X 坐标，米；有限实数且在地图范围内。'},
            'y':{'type':'number','description':'当前地图 Y 坐标，米；有限实数且在地图范围内。'},
            'yaw':{'type':'number','description':'地图朝向，弧度；有限实数，常用范围 [-π,π]。'},
            'speed':{'type':'number','minimum':.1,'maximum':1.,'default':.5,
                     'description':f"导航速度比例 [0.1,1.0]，默认0.5；1.0对应{self.navigation.config.get('max_speed_mps',.5)}m/s。"},
            'password':{'type':'string','format':'password','x-sensitive':True,
                        'description':'由操作者提供的受保护操作密码；须先在部署配置或卡片配置中设置，无默认密码。'},
            'timeout_ms':{'type':'integer','minimum':1000,'maximum':120000,'description':'重定位等待时间，1000–120000毫秒，默认30000。'}}
        schema=action_schema(actions,props)
        _motion_schema(schema, self.MOTION_ACTIONS)
        schema.update({'x-resource':'base','x-is-dangerous':True,
                       'x-completion':{'actions':['navigate_to_tag','navigate_to_pose','relocalize'],'timeout':310},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop_nav'},'on_interrupt_all':{'action':'stop_nav'}}})
        result=tool('controlled_spatial','actuator','Y1建图、打点、地图选择、重定位和导航；共享功能接口遵循天轶。Y1未验证的墙线/路网操作不暴露。',schema)
        result['configSchema']={'type':'object','properties':{
            'password':{'type':'string','format':'password','scope':'shared','x-sensitive':True,
                        'description':'部署时配置的建图/删除操作密码；无默认值，未配置时禁止受保护操作。'}}}
        return result

    def start(self):
        return {'state':'idle'}
    def stop(self):
        return self.dispatch('stop',{})

    def _active(self):
        return self.navigation if self.navigation.active else self.localization if self.localization.active else None

    def dispatch(self, action, args):
        args = dict(args)
        try:
            # Read-only status and stop paths must never queue behind a stalled worker RPC.
            if action == 'info':
                status = self.worker.call('spatial.status')
                with self.lock:
                    mapping, active, started = self.mapping, self._active(), self.started
                    protected = self._password is not None
                return {
                    'state': 'mapping' if mapping else 'running' if active else 'ready' if started else 'idle',
                    **status,
                    'driver_navigation': self.navigation.dispatch('info', {}),
                    'relocalization': self.localization.dispatch('info', {}),
                    'protected_operations_enabled': protected,
                }
            if action == 'get_localization_quality':
                return {'localization': self.worker.call('spatial.status')['localization'], 'numeric_quality_available': False}
            if action in ('list_maps', 'list_tags', 'get_pose'):
                return self.worker.call('spatial.' + action, **args)
            if action in ('stop', 'stop_nav'):
                with self.lock:
                    active = self._active()
                result = active.dispatch('stop', {}) if active else {'state': 'idle'}
                with self.lock:
                    if self.mapping and action == 'stop':
                        return {'state': 'error', 'error': 'mapping_active; use stop_mapping to save it',
                                'navigation_stop': result}
                    if action == 'stop' and result.get('state') != 'error':
                        self.started = False
                return result
            if action == 'action_status':
                with self.lock:
                    active = self._active()
                if active:
                    return active.dispatch('action_status', {})
                return {'state': 'idle', 'navigation': self.navigation.latest,
                        'relocalization': self.localization.latest}
        except Exception as exc:
            return {'state': 'error', 'error': str(exc)}
        with self.lock:
            try:
                if action=='config':
                    if self.mapping or self._active():
                        raise ValueError('stop_before_password_config')
                    password=args.get('password')
                    if not isinstance(password,str):
                        raise ValueError('password_must_be_string')
                    self._password=password if password.strip() else None
                    return {'state':'ready' if self.started else 'idle'}
                if action in ('start_mapping','untag_place','delete_map'):
                    if self._password is None:
                        raise ValueError('protected_operations_password_not_configured')
                    supplied=args.get('password')
                    if not isinstance(supplied,str) or not hmac.compare_digest(supplied.encode(),self._password.encode()):
                        raise ValueError('operator_password_required')
                # Passwords stay at this UI-operation boundary, not in worker
                # requests. Internal map mutation intent is not user consent.
                args.pop('password',None)
                if action in self.MOTION_ACTIONS:
                    _require_confirmation(args)
                # Worker map-mutation intent is separate from motion consent.
                # Never add either confirmation to a navigation request.
                if action in ('start_mapping','stop_mapping','load_map','delete_map','tag_place','untag_place'):
                    args['confirm'] = True
                if action in ('navigate_to_pose','navigate_to_tag'):
                    ratio=_finite_number(args.get('speed',.5),'speed')
                    if not .1<=ratio<=1:
                        raise ValueError('speed_ratio_must_be_0.1_to_1')
                    args['speed']=ratio*float(self.navigation.config.get('max_speed_mps',.5))
                if action=='start':
                    self.started=True
                    return {'state':'ready'}
                if action in ('start_mapping','stop_mapping'):
                    if self._active():
                        raise ValueError('stop_active_navigation_before_mapping')
                    if action=='start_mapping':
                        # Short admission excludes concurrent actions during start.
                        self.gate.claim(self.mapping_owner)
                        self.mapping=True
                        try:
                            return self.worker.call('spatial.start_mapping',**args)
                        except Exception:
                            try:self.mapping=self.worker.call('spatial.status').get('mapping_owned',True)
                            except Exception:pass
                            raise
                        finally:
                            # Manual base_drive/servo must remain usable while collecting scans.
                            self.gate.release(self.mapping_owner)
                    self.gate.claim(self.mapping_owner)
                    try:
                        out=self.worker.call('spatial.stop_mapping',**args)
                        if out.get('terminal_confirmed'):
                            self.mapping=False
                        return out
                    finally:self.gate.release(self.mapping_owner)
                if action in ('navigate_to_pose','navigate_to_tag','relocalize'):
                    if self.mapping:
                        raise ValueError('complete_mapping_before_navigation')
                    if self._active():
                        raise ValueError('controlled_spatial_action_active')
                    if action=='relocalize':
                        status=self.worker.call('spatial.status')
                        if status.get('mapping',{}).get('state')=='MAPPING_STATE_MAPPING':
                            raise ValueError('mapping_active; finish mapping before relocalize')
                        if not status.get('active_map_uuid'):
                            raise ValueError('load_map_before_relocalize')
                        return self.localization.dispatch('localize',args)
                    if action=='navigate_to_tag':
                        target=self.worker.call('spatial.resolve_tag',**args)
                        args={**args,**target}
                    else:args={**args,**self.worker.call('spatial.resolve_map',**args)}
                    pose=self.worker.call('spatial.get_pose')
                    if not pose.get('available') or pose.get('map_uuid')!=args['map_uuid']:
                        raise ValueError('localization_tracking_in_selected_map_required')
                    return self.navigation.dispatch('move_to',args)
                if action in ('load_map','delete_map','tag_place','untag_place'):
                    if self._active() or (self.mapping and action in ('load_map','delete_map')):
                        raise ValueError('stop_active_spatial_operation_before_map_mutation')
                    # Map edits must not race another card moving the robot.
                    owner='cruzr_map_edit'
                    self.gate.claim(owner)
                    try:
                        params=dict(args)
                        if action=='tag_place' and any(k in args for k in ('x','y','yaw')):
                            params['pose']={'position':{'x':_finite_number(args.get('x'),'x'),'y':_finite_number(args.get('y'),'y')},
                                            'rotation':_finite_number(args.get('yaw'),'yaw')}
                        return self.worker.call('spatial.'+action,**params)
                    finally:self.gate.release(owner)
                if action in ('list_maps','list_tags','get_pose'):
                    return self.worker.call('spatial.'+action,**args)
                raise ValueError('unknown_controlled_spatial_action')
            except Exception as exc:return {'state':'error','error':str(exc)}
