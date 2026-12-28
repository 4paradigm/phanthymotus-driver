"""T800 C-guide adapter.

This is a transport-neutral boundary for the Motus card. Production wiring can
inject a Nav2 client and a single loco sink. It deliberately never creates a
vendor publisher by itself, so importing it is safe on a development machine.
"""
from __future__ import annotations
from dataclasses import dataclass
import math, time, uuid

@dataclass(frozen=True)
class GuideMap:
    map_id: str
    map_version: str
    localized: bool

@dataclass
class ActiveGoal:
    action_id: str
    goal_uuid: str
    tag_name: str
    map_version: str
    accepted_at: float
    state: str = 'accepted'

class GuideAdapterError(RuntimeError): pass

class TaggedVelocityLease:
    """One current goal owns Twist. Untagged or stale packets are rejected."""
    def __init__(self, speed_limit=.4, watchdog_s=.25, clock=time.monotonic, sink=None):
        self.speed_limit=float(speed_limit); self.watchdog_s=float(watchdog_s); self.clock=clock
        self.sink=sink or (lambda v: None); self.current_uuid=None; self.last=0.; self.value=(0.,0.,0.); self.reason=None
    def bind(self, goal_uuid):
        self.stop('goal_switch'); self.current_uuid=goal_uuid; self.reason=None; self.last=self.clock()
    def receive(self, goal_uuid, values):
        if goal_uuid != self.current_uuid or self.reason: return {'accepted':False,'reason':'stale_goal'}
        if len(values)!=3 or any(not math.isfinite(float(v)) for v in values): return {'accepted':False,'reason':'invalid_twist'}
        vx,vy,w=map(float,values)
        if math.hypot(vx,vy)>self.speed_limit or abs(w)>.55:
            self.stop('speed_limit'); return {'accepted':False,'reason':'speed_limit'}
        self.value=(vx,vy,w); self.last=self.clock(); self.sink(self.value)
        return {'accepted':True,'goal_uuid':goal_uuid}
    def tick(self):
        if self.current_uuid and self.clock()-self.last>self.watchdog_s: self.stop('command_timeout')
        return self.value
    def stop(self, reason='stopped'):
        self.value=(0.,0.,0.); self.reason=reason; self.sink(self.value)

class T800GuideNavAdapter:
    """Input/output contract between controlled_spatial and Nav2.

    `navigate_to_tag` input is a tag and exact map identity. Its output contains
    the target pose, Motus action id and Nav2 UUID. Callbacks are accepted only
    when both identifiers and the active map match.
    """
    def __init__(self, stations, nav_client, map_state, clock=time.monotonic, stop_output=None,
                 velocity_sink=None, terminal_callback=None):
        self.stations=stations; self.nav_client=nav_client; self.map_state=map_state; self.clock=clock
        self.stop_output=stop_output or (lambda: None); self.active=None
        self.terminal_callback=terminal_callback
        self.lease=TaggedVelocityLease(sink=velocity_sink, clock=clock)
    def navigate_to_tag(self, tag_name, action_id=None, map_id=None, map_version=None):
        if not self.map_state.localized: raise GuideAdapterError('localization_not_ready')
        if map_id != self.map_state.map_id or map_version != self.map_state.map_version: raise GuideAdapterError('map_mismatch')
        station=self.stations.get(tag_name)
        if station is None: raise GuideAdapterError('unknown_tag')
        if station['map_id'] != map_id or station['map_version'] != map_version: raise GuideAdapterError('station_map_mismatch')
        return self._start_goal(tag_name, station['x_m'], station['y_m'], station['yaw_rad'], action_id, map_version)
    def navigate_to_pose(self, x_m, y_m, yaw_rad, action_id=None, map_id=None, map_version=None):
        if not self.map_state.localized: raise GuideAdapterError('localization_not_ready')
        if map_id != self.map_state.map_id or map_version != self.map_state.map_version: raise GuideAdapterError('map_mismatch')
        values = (float(x_m), float(y_m), float(yaw_rad))
        if not all(math.isfinite(value) for value in values): raise GuideAdapterError('invalid_pose')
        return self._start_goal('pose', *values, action_id, map_version)
    def _start_goal(self, tag_name, x_m, y_m, yaw_rad, action_id, map_version):
        if self.active is not None: raise GuideAdapterError('navigation_active')
        action_id=action_id or 't800-guide-'+uuid.uuid4().hex[:12]
        goal=self.nav_client.send_goal(x_m, y_m, yaw_rad)
        goal_uuid=str(goal['goal_uuid'])
        self.active=ActiveGoal(action_id,goal_uuid,tag_name,map_version,self.clock())
        self.lease.bind(goal_uuid)
        return {'state':'accepted','action_id':action_id,'goal_uuid':goal_uuid,'tag_name':tag_name,'frame_id':'map','target':{'x_m':x_m,'y_m':y_m,'yaw_rad':yaw_rad},'map_version':map_version}
    def callback(self, action_id, goal_uuid, state, **payload):
        g=self.active
        if g is None or (action_id,goal_uuid)!=(g.action_id,g.goal_uuid): return {'accepted':False,'reason':'stale_goal'}
        if state in ('succeeded','cancelled','rejected','aborted','timeout'):
            g.state=state; self.lease.stop(state)
            result={'accepted':True,'state':state,'action_id':action_id,'goal_uuid':goal_uuid,**payload}
            if self.terminal_callback is not None:
                self.terminal_callback(result)
            self.active=None
            return result
        return {'accepted':True,'state':state,'action_id':action_id,'goal_uuid':goal_uuid,**payload}
    def stop_nav(self, action_id=None, goal_uuid=None):
        g=self.active
        if g is None: self.stop_output(); return {'state':'idle','stopped':True}
        if action_id and action_id!=g.action_id or goal_uuid and goal_uuid!=g.goal_uuid: return {'state':'ignored','reason':'stale_goal'}
        self.nav_client.cancel_goal(g.goal_uuid); self.lease.stop('stop_nav'); self.stop_output()
        out={'state':'canceling','action_id':g.action_id,'goal_uuid':g.goal_uuid}; g.state='canceling'; return out
    def get_pose(self, pose_provider):
        pose=pose_provider(); return {'frame_id':'map','x_m':float(pose[0]),'y_m':float(pose[1]),'yaw_rad':float(pose[2]),'stamp_monotonic':self.clock()}

    def receive_velocity(self, goal_uuid, values):
        """Consume an untagged Nav2 Twist only through the current UUID lease."""
        return self.lease.receive(goal_uuid, values)

    def tick_velocity(self):
        return self.lease.tick()
