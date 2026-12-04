"""Y1 controlled mapping, places, relocalization and navigation in one card."""
import threading
from cards import BuiltinSkillPlugin
from device import _finite_number, _require_confirmation
from common.vendor_runtime import action_schema,tool


class LocalizationWorkflow(BuiltinSkillPlugin):
    def _instruction(self,args):
        out={}
        if any(k in args for k in ('x','y','yaw')):
            out['pose']={'position':{'x':_finite_number(args.get('x'),'x'),'y':_finite_number(args.get('y'),'y')},
                         'rotation':_finite_number(args.get('yaw'),'yaw')}
        timeout=args.get('timeout_ms',30000)
        if type(timeout) is not int or not 1000<=timeout<=120000:raise ValueError('timeout_ms_out_of_range')
        out['timeoutMs']=timeout
        return out


class ControlledSpatial:
    def __init__(self,config,worker,gate):
        self.worker,self.gate,self.lock=worker,gate,threading.RLock()
        self.navigation=BuiltinSkillPlugin(config,worker,'controlled_spatial','Navigation','base',gate=gate)
        self.localization=LocalizationWorkflow(config,worker,'controlled_spatial','Localization','base',gate=gate)
        self.mapping=False
        self.started=False
        self.mapping_owner='cruzr_mapping'

    def get_tool(self):
        actions={
            'start':([], '就绪，不自动建图或定位。'), 'stop':([], '取消本卡导航/重定位；建图中拒绝静默丢弃地图。'),
            'info':([], '读取建图、地图、定位及导航真实状态。'),
            'start_mapping':(['map_name','confirm'],'开启原厂建图；通过base_drive手动采集，完成后stop_mapping保存。'),
            'stop_mapping':(['confirm'],'完成并保存本卡创建的地图。'),
            'list_maps':([], '列出现有地图。'), 'delete_map':(['map_uuid','confirm'],'删除非活动地图。'),
            'load_map':(['map_uuid','confirm'],'选择默认地图并读取实际活动状态。'),
            'tag_place':(['name','map_uuid','x','y','yaw','confirm'],'打点；省略坐标时使用有效的当前地图定位。'),
            'untag_place':(['name','map_uuid','confirm'],'删除指定地图中的点。'), 'list_tags':(['map_uuid'],'列出地图标记。'),
            'get_pose':([], '读取tracking状态下的地图位姿，不用odom冒充定位。'),
            'get_localization_quality':([], '返回原厂定位状态，无虚构置信度。'),
            'relocalize':(['x','y','yaw','timeout_ms','confirm_motion'],'调用原厂Localization，可提供初始位姿；以工作流终态完成。'),
            'navigate_to_tag':(['tag_name','map_uuid','speed','confirm_motion'],'导航至地图点。'),
            'navigate_to_pose':(['x','y','yaw','map_uuid','speed','confirm_motion'],'导航至地图坐标，米/弧度。'),
            'stop_nav':([], '停止本卡导航/重定位，不取消原厂操作员任务。'),
            'action_status':([], '查询本卡动作终态与未知结果。')}
        props={k:{'type':'string'} for k in ('map_name','map_uuid','name','tag_name','description')}
        props.update({k:{'type':'number'} for k in ('x','y','yaw','speed')})
        props.update(confirm={'type':'boolean'},confirm_motion={'type':'boolean'},timeout_ms={'type':'integer'})
        props.update(
            map_name={'type':'string','minLength':1,'maxLength':128,'description':'地图名称，1–128 个字符，不可为空白。'},
            map_uuid={'type':'string','description':'list_maps 返回的已有地图 UUID；可选参数省略时使用当前地图。'},
            name={'type':'string','minLength':1,'maxLength':128,'description':'标记名称，1–128 个字符，不可为空白。'},
            tag_name={'type':'string','minLength':1,'maxLength':128,'description':'list_tags 返回的标记名称，1–128 个字符。'},
            description={'type':'string','description':'标记备注文本；可留空。'},
            x={'type':'number','description':'当前地图 X 坐标，米；有限实数且在地图范围内，打点省略时使用有效定位。'},
            y={'type':'number','description':'当前地图 Y 坐标，米；有限实数且在地图范围内，打点省略时使用有效定位。'},
            yaw={'type':'number','description':'地图朝向，弧度；有限实数，常用范围 [-π, π]。'},
            speed={'type':'number','exclusiveMinimum':0,'maximum':float(self.navigation.config.get('max_speed_mps',.1)),
                   'description':f"导航速度，m/s；范围 (0, {self.navigation.config.get('max_speed_mps',.1)}]。"},
            timeout_ms={'type':'integer','minimum':1000,'maximum':120000,'description':'重定位等待时间，毫秒；整数范围 [1000, 120000]，默认 30000。'},
            confirm={'type':'boolean','description':'true/false；修改地图或标记时必须为 true。'},
            confirm_motion={'type':'boolean','description':'true/false；执行运动必须为 true，确认周围安全并准备急停。'})
        schema=action_schema(actions,props)
        schema.update({'x-resource':['base','map'],'x-is-dangerous':True,
                       'x-completion':{'actions':['navigate_to_tag','navigate_to_pose','relocalize'],'timeout':310}})
        return tool('controlled_spatial','actuator','Y1建图、地图选择、打点、重定位及导航一体卡；原厂SLAM/工作流接口。',schema)

    def start(self):return {'state':'idle'}
    def stop(self):return self.dispatch('stop',{})

    def _active(self):
        return self.navigation if self.navigation.active else self.localization if self.localization.active else None

    def dispatch(self,action,args):
        with self.lock:
            try:
                if action=='start':
                    self.started=True
                    return {'state':'ready'}
                if action=='info':
                    return {'state':'mapping' if self.mapping else 'running' if self._active() else 'ready' if self.started else 'idle',
                            **self.worker.call('spatial.status'), 'driver_navigation':self.navigation.dispatch('info',{}),
                            'relocalization':self.localization.dispatch('info',{})}
                if action=='get_localization_quality':
                    return {'localization':self.worker.call('spatial.status')['localization'],'numeric_quality_available':False}
                if action in ('stop','stop_nav'):
                    active=self._active()
                    result=active.dispatch('stop',{}) if active else {'state':'idle'}
                    if self.mapping and action=='stop':
                        return {'state':'error','error':'mapping_active; use stop_mapping(confirm=true) to save it',
                                'navigation_stop':result}
                    if action=='stop' and result.get('state')!='error':self.started=False
                    return result
                if action=='action_status':
                    active=self._active()
                    return active.dispatch('action_status',{}) if active else {'state':'idle','navigation':self.navigation.latest,
                                                                                 'relocalization':self.localization.latest}
                if action in ('start_mapping','stop_mapping'):
                    if args.get('confirm') is not True:raise ValueError('confirm=true required')
                    if self._active():raise ValueError('stop_active_navigation_before_mapping')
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
                        if out.get('terminal_confirmed'):self.mapping=False
                        return out
                    finally:self.gate.release(self.mapping_owner)
                if action in ('navigate_to_pose','navigate_to_tag','relocalize'):
                    _require_confirmation(args)
                    if self.mapping:raise ValueError('complete_mapping_before_navigation')
                    if self._active():raise ValueError('controlled_spatial_action_active')
                    if action=='relocalize':
                        status=self.worker.call('spatial.status')
                        if status.get('mapping',{}).get('state')=='MAPPING_STATE_MAPPING':raise ValueError('mapping_active; finish mapping before relocalize')
                        if not status.get('active_map_uuid'):raise ValueError('load_map_before_relocalize')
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
                    if self.mapping or self._active():raise ValueError('stop_active_spatial_operation_before_map_mutation')
                    if args.get('confirm') is not True:raise ValueError('confirm=true required')
                    # Map edits must not race another card moving the robot.
                    owner='cruzr_map_edit';self.gate.claim(owner)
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
