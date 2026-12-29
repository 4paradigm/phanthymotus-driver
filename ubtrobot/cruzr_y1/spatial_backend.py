"""Named adapters for the installed Y1 map/mapping/localization services."""
import threading
from uuid import uuid4
import math
import time
from firmware_rpc import rpc_options

PREFIX='rosanext.navigation.grpc.'
CHASSIS='rosa.hardware.grpc.Chassis'
AUTO='CHASSIS_MODE_AUTONOMOUS'
FREE='CHASSIS_MODE_FREE_DRIVE'
PARKED='CHASSIS_MODE_PARKED'


class MapTags:
    """Driver-owned points keyed by real map UUID; no vendor marker-type guesses."""
    def __init__(self,path):
        import json
        from pathlib import Path
        self.path=Path(path)
        self.tags=json.loads(self.path.read_text()) if self.path.exists() else {}
        if not isinstance(self.tags,dict):
            raise ValueError('invalid_spatial_tags_file')

    def list(self,uuid):
        return list(self.tags.get(uuid,[]))

    def save(self,uuid,tags):
        import json
        import os
        import tempfile
        self.path.parent.mkdir(parents=True,exist_ok=True)
        updated={**self.tags,uuid:tags}
        fd,name=tempfile.mkstemp(prefix='.y1-tags-',dir=self.path.parent)
        try:
            with os.fdopen(fd,'w') as f:
                json.dump(updated,f,ensure_ascii=False,allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(name,self.path)
        finally:
            if os.path.exists(name):
                os.unlink(name)
        self.tags=updated


class SpatialBackend:
    def __init__(self,rpc,skills,tags=None):
        self.rpc,self.skills,self.lock=rpc,skills,threading.RLock()
        self.tags=tags
        self.mapping_owned=False
        self.mapping_name=None
        self.mapping_uuid=None
        self.mapping_original_mode=None
        self.mapping_restore_pending=False
        self.mapping_saved=None

    def invoke(self,service,method,args=None,*,budget=None):
        # Firmware uses fixed endpoints declared in /etc/robot/pnc/config.toml;
        # Mapper, Localizer and MapRepository all share SLAM's port 3005.
        return self.rpc.call('navigator' if service=='Navigator' else 'slam',PREFIX+service,method,args,
                             **rpc_options(budget))

    def maps(self):
        return self.invoke('MapRepository','FindAllMaps').get('value',[])

    def saved_grid(self,params):
        import re
        from io import BytesIO
        from urllib.request import build_opener,HTTPRedirectHandler,ProxyHandler
        from PIL import Image
        m=self.find(params)
        uuid=m['uuid']
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,128}',uuid):
            raise ValueError('invalid_saved_map_uuid')
        path='/download/image/'+uuid+'.png'
        if m.get('base_map')!=path:
            raise ValueError('unverified_saved_map_image_path')
        class NoRedirect(HTTPRedirectHandler):
            def redirect_request(self,*args,**kwargs):
                return None
        with build_opener(ProxyHandler({}),NoRedirect()).open('http://192.168.1.4:8080'+path,timeout=2) as response:
            raw=response.read(8*1024*1024+1)
        if len(raw)>8*1024*1024:
            raise ValueError('saved_map_image_too_large')
        with Image.open(BytesIO(raw)) as image:
            if image.format!='PNG' or image.size!=(m['w'],m['h']) or image.width*image.height>4_000_000:
                raise ValueError('saved_map_image_geometry_mismatch')
            # Verified vendor PNG: white=free, gray128=unknown, probability
            # encoded as 255*(1-p). PNG top row is grid's final Y row.
            pixels=image.convert('L').transpose(Image.Transpose.FLIP_TOP_BOTTOM).tobytes()
        data=bytes(255 if v==128 else round((255-v)*100/255) for v in pixels)
        return {'source_state':'running','source':'factory_saved_png','map_uuid':uuid,
                'width':m['w'],'height':m['h'],'resolution':m['resolution'],
                'header':{'frame_id':'map'},'origin':{'position':{**m['origin'],'z':0.},
                'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}},'data_bytes':data}

    def chassis(self):
        raw=self.rpc.call('navigation',CHASSIS,'ObserveStatus')
        current=raw.get('current',{})
        if (current.get('mode') not in (AUTO,FREE,PARKED) or current.get('moving') is not False
                or current.get('estop') is not False or current.get('fault') is not False):
            raise RuntimeError('mapping_requires_stationary_healthy_chassis_with_known_mode')
        return current

    def wait_mode(self,expected):
        for _ in range(10):
            if self.chassis()['mode']==expected:
                return
            time.sleep(.1)
        raise RuntimeError('mapping_chassis_mode_transition_unconfirmed')

    def restore_mode(self):
        if not self.mapping_restore_pending:
            return 'unchanged'
        current=self.chassis()['mode']
        if current!=FREE:
            # Do not overwrite a subsequent mode change by another operator.
            self.mapping_restore_pending=False
            return 'external_mode_change_preserved'
        method={AUTO:'Stop',PARKED:'Park'}[self.mapping_original_mode]
        self.rpc.call('navigation',CHASSIS,method)
        self.wait_mode(self.mapping_original_mode)
        self.mapping_restore_pending=False
        return 'restored'

    def find(self,params):
        maps=self.maps()
        uuid=params.get('map_uuid')
        name=params.get('map_name')
        if not uuid and not name:
            uuid=self.invoke('MapRepository','GetActiveMapUuid').get('value')
        matches=[m for m in maps if m.get('uuid')==uuid] if uuid else [m for m in maps if m.get('name')==name]
        if len(matches)!=1:
            raise ValueError('map_missing_or_ambiguous; select map_uuid or unique map_name')
        return matches[0]

    def idle(self, *, budget=None, timing=None):
        if budget is None:
            self.skills.assert_factory_idle()
        else:
            self.skills.assert_factory_idle(budget=budget)
        if timing:
            timing.enter('navigation')
        status=self.invoke('Navigator','GetStatus',budget=budget).get('value',{}).get('state')
        if status not in ('NAVIGATION_STATE_STOPPED','NAVIGATION_STATE_COMPLETED','NAVIGATION_STATE_ABORTED','NAVIGATION_STATE_IDLE'):
            raise RuntimeError('factory_navigator_busy_or_unknown')

    def tag_map(self,params):
        if not self.mapping_owned:
            return self.find(params)
        status=self.invoke('Mapper','GetStatus').get('value',{})
        uuid=status.get('map_uuid')
        if status.get('state')!='MAPPING_STATE_MAPPING' or not uuid:
            raise RuntimeError('mapping_map_uuid_unavailable; cannot_bind_tags_to_new_map')
        if self.mapping_uuid and uuid!=self.mapping_uuid:
            raise RuntimeError('mapping_map_uuid_changed; tag_frame_unconfirmed')
        if ((params.get('map_uuid') and params['map_uuid']!=uuid) or
                (params.get('map_name') and params['map_name']!=self.mapping_name)):
            raise ValueError('tag_target_must_be_current_mapping_map')
        self.mapping_uuid=uuid
        return {'uuid':uuid,'name':self.mapping_name}

    def call(self,method,params):
        with self.lock:
            action=method.removeprefix('spatial.')
            if action=='status':
                loc=self.invoke('Localizer','GetStatus').get('value',{})
                if loc.get('state')!='LOCALIZATION_STATE_TRACKING':
                    loc.pop('pose',None)
                    loc['pose_available']=False
                return {'mapping':self.invoke('Mapper','GetStatus').get('value',{}),
                        'localization':loc,
                        'navigation':self.invoke('Navigator','GetStatus').get('value',{}),
                        'active_map_uuid':self.invoke('MapRepository','GetActiveMapUuid').get('value'),
                        'mapping_owned':self.mapping_owned,
                        'mapping_original_mode':self.mapping_original_mode,
                        'mapping_restore_pending':self.mapping_restore_pending,
                        'mapping_saved':self.mapping_saved}
            if action=='list_maps':
                return {'maps':[{k:m.get(k) for k in ('uuid','name','w','h','resolution','created_at','updated_at')} for m in self.maps()]}
            if action=='resolve_map':
                m=self.find(params)
                return {'map_uuid':m['uuid'],'map_name':m.get('name')}
            if action=='saved_grid':
                return self.saved_grid(params)
            if action=='visual_map':
                active=self.invoke('MapRepository','GetActiveMapUuid').get('value')
                maps=self.maps()
                uuid=params.get('map_uuid') or active
                matches=[m for m in maps if m.get('uuid')==uuid]
                if uuid and len(matches)!=1:
                    raise ValueError('map_missing_or_ambiguous')
                m=matches[0] if matches else None
                return {'active_map_uuid':active,
                        'map':{k:m.get(k) for k in ('uuid','name','w','h','resolution','origin','markers','virtual_walls')} if m else None,
                        'maps':[{k:v.get(k) for k in ('uuid','name')} for v in maps],
                        'tags':self.tags.list(uuid) if uuid and self.tags else []}
            if action in ('start_mapping','stop_mapping','load_map','delete_map','tag_place','untag_place'):
                if params.get('confirm') is not True:
                    raise ValueError('confirm=true required for map mutation')
            if action=='start_mapping':
                self.idle()
                if self.mapping_owned:
                    raise RuntimeError('mapping_already_owned')
                state=self.invoke('Mapper','GetStatus').get('value',{}).get('state')
                if state!='MAPPING_STATE_IDLE':
                    raise RuntimeError('factory_mapper_busy_or_unknown')
                name=params.get('map_name')
                if not isinstance(name,str) or not name.strip() or len(name)>128:
                    raise ValueError('map_name_required')
                original=self.chassis()['mode']
                # Mark before RPC: a timeout may already have changed the robot.
                self.mapping_owned=True
                self.mapping_name=name
                self.mapping_uuid=None
                self.mapping_original_mode=original
                self.mapping_saved=None
                self.invoke('Mapper','StartMapping',{'options':{}})
                if original!=FREE:
                    # A timeout can still release the brake; retain the restore
                    # intent and mapping ownership rather than replaying.
                    self.mapping_restore_pending=True
                    self.rpc.call('navigation',CHASSIS,'EnterFreeDrive')
                    self.wait_mode(FREE)
                return {'state':'mapping','mapping_owned':True,'chassis_mode':FREE,
                        'original_chassis_mode':original}
            if action=='stop_mapping':
                if not self.mapping_owned:
                    raise RuntimeError('cannot_complete_another_clients_mapping')
                self.chassis()  # Do not apply brakes/park while still being pushed.
                if self.mapping_saved is None:
                    self.invoke('Mapper','CompleteMapping')
                    status=self.invoke('Mapper','GetStatus').get('value',{})
                    if status.get('state') not in ('MAPPING_STATE_IDLE','MAPPING_STATE_COMPLETED'):
                        return {'state':'saving','terminal_confirmed':False,'status':status}
                    uuid=status.get('map_uuid')
                    if not uuid:
                        raise RuntimeError('mapping_saved_map_uuid_missing; outcome_unknown')
                    if self.mapping_uuid and uuid!=self.mapping_uuid:
                        raise RuntimeError('saved_map_uuid_differs_from_mapping_tags; tag_frame_unconfirmed')
                    saved=self.find({'map_uuid':uuid})
                    saved['name']=self.mapping_name
                    self.invoke('MapRepository','SaveMap',{'robot_map':saved})
                    self.mapping_saved={'map_uuid':uuid,'map_name':saved['name']}
                restored=self.restore_mode()
                result={**self.mapping_saved,'chassis_mode_restore':restored}
                self.mapping_owned=False
                self.mapping_name=None
                self.mapping_uuid=None
                return {'state':'ready','terminal_confirmed':True,**result}
            if action=='load_map':
                self.idle()
                if self.mapping_owned:
                    raise RuntimeError('complete_mapping_before_load')
                m=self.find(params)
                self.invoke('MapRepository','SaveDefaultMapUuid',{'uuid':m['uuid']})
                # Changing default is a load request, not proof of active localization.
                active=self.invoke('MapRepository','GetActiveMapUuid').get('value')
                return {'state':'ready' if active==m['uuid'] else 'loading','map_uuid':m['uuid'],
                        'active_map_uuid':active,'terminal_confirmed':active==m['uuid']}
            if action=='get_pose':
                loc=self.invoke('Localizer','GetStatus').get('value',{})
                # MAP_LOADING may contain uninitialized numeric pose fields on this firmware.
                if loc.get('state')!='LOCALIZATION_STATE_TRACKING':
                    return {'available':False,'localization_state':loc.get('state')}
                pose=loc.get('pose',{})
                point=pose.get('position',{})
                values=[point.get('x'),point.get('y'),pose.get('rotation')]
                if not loc.get('map_uuid') or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or abs(v)>1e6 for v in values):
                    return {'available':False,'reason':'invalid_localization_pose_or_map'}
                return {'available':True,**loc}
            m=self.tag_map(params) if action in ('tag_place','untag_place','list_tags') else self.find(params)
            if action=='delete_map':
                self.idle()
                active=self.invoke('MapRepository','GetActiveMapUuid').get('value')
                if self.mapping_owned or m['uuid']==active:
                    raise RuntimeError('cannot_delete_active_or_mapping_map')
                self.invoke('MapRepository','DeleteMapByUuids',{'uuids':[m['uuid']]})
                return {'deleted':m['uuid']}
            if action=='list_tags':
                return {'map_uuid':m['uuid'],'tags':self.tags.list(m['uuid']),'storage':'jetson_driver'}
            if action=='resolve_tag':
                tags=[t for t in self.tags.list(m['uuid']) if t.get('name')==params.get('tag_name')]
                if len(tags)!=1:
                    raise ValueError('tag_missing_or_ambiguous')
                t=tags[0]
                return {'map_uuid':m['uuid'],'x':t['position']['x'],'y':t['position']['y'],'yaw':t.get('rotation',0)}
            if action in ('tag_place','untag_place'):
                name=params.get('name')
                if not isinstance(name,str) or not name.strip() or len(name)>128:
                    raise ValueError('tag_name_required')
                tags=self.tags.list(m['uuid'])
                if action=='tag_place':
                    if any(t.get('name')==name for t in tags):
                        raise ValueError('tag_exists; remove explicitly first')
                    pose=params.get('pose')
                    if self.mapping_owned and pose is not None:
                        raise ValueError('mapping_tags_require_measured_pose')
                    if pose is None:
                        current=self.call('spatial.get_pose',{})
                        if not current.get('available') or current.get('map_uuid')!=m['uuid']:
                            raise RuntimeError('fresh_localized_pose_for_selected_map_required')
                        pose=current['pose']
                    tags.append({'id':uuid4().hex,'name':name,'description':params.get('description',''),
                                 'position':pose['position'],'rotation':pose['rotation']})
                else:
                    if sum(t.get('name')==name for t in tags)!=1:
                        raise ValueError('tag_missing_or_ambiguous')
                    tags=[t for t in tags if t.get('name')!=name]
                self.tags.save(m['uuid'],tags)
                return {'map_uuid':m['uuid'],'tags':tags}
            raise ValueError('unsupported_spatial_action')
