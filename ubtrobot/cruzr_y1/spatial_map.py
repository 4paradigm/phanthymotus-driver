"""Read-only factory-map display in Tianyi's sensor/mapping wire format."""
from array import array
from collections import deque
import json
import math
import struct
import threading
import time

from common.vendor_runtime import action_schema, tool

MAX_POINTS = 80000
MAX_TAG_POINTS = 20000


def _marker_template():
    # Same pillar, shaft and filled arrowhead geometry as Tianyi, without NumPy.
    points = [(.14*math.cos(i*math.tau/24), .14*math.sin(i*math.tau/24), .04+.78*j/19)
              for j in range(20) for i in range(24)]
    points += [(d*.38/27, lateral, .14+dz)
               for d in range(28) for lateral in (-.035,0.,.035) for dz in (-.025,0.,.025)]
    for i in range(18):
        d=.30+.25*i/17
        width=.16*(1-(d-.30)/.25)
        points += [(d,-width+2*width*j/8,.14+dz) for j in range(9) for dz in (-.03,0.,.03)]
    return tuple(points)


MARKER = _marker_template()


def tag_points(tags):
    if not tags:
        return []
    # Sample across the whole template, retaining every tag within a fixed
    # budget before allocation; map density cannot erase the markers.
    samples=min(len(MARKER),MAX_TAG_POINTS//len(tags))
    indices=[round(i*(len(MARKER)-1)/max(1,samples-1)) for i in range(samples)]
    points=[]
    for tag in tags:
        c,s=math.cos(tag['yaw']),math.sin(tag['yaw'])
        points += [(tag['x']+c*x-s*y,tag['y']+s*x+c*y,z) for x,y,z in (MARKER[i] for i in indices)]
    return points


def number(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or abs(value) > 1e6:
        raise ValueError('invalid_map_coordinate')
    return float(value)


def display_yaw(rotation):
    """Y1 Localizer/Marker rotation is degrees; mapping geometry uses radians.

    Convert by source contract, never by magnitude (small degree values are
    still degrees). Stored tags and native navigation requests remain intact.
    """
    return math.radians(math.remainder(number(rotation), 360.))


def line(a, b, z):
    x, y, bx, by = (number(v) for v in (a['x'], a['y'], b['x'], b['y']))
    count = min(500, max(1, math.ceil(math.hypot(bx-x, by-y)/.06)))
    return [(x+(bx-x)*i/count, y+(by-y)*i/count, z) for i in range(count+1)]


def grid_points(grid, robot_map):
    """Standard ROS OccupancyGrid cells, transformed with its full origin yaw."""
    if not grid or grid.get('source_state') != 'running':
        return [], 'occupancy_grid_unavailable'
    frame = (grid.get('header') or {}).get('frame_id', '').lstrip('/')
    if frame not in ('map', (robot_map or {}).get('uuid')):
        return [], 'occupancy_grid_frame_unverified'
    width, height = grid['width'], grid['height']
    if type(width) is not int or type(height) is not int or min(width,height) <= 0 or width*height > 4_000_000:
        raise ValueError('invalid_grid_dimensions')
    raw = grid['data_bytes']
    if len(raw) != width*height:
        raise ValueError('occupancy_grid_truncated')
    resolution = number(grid['resolution'])
    if resolution <= 0:
        raise ValueError('invalid_grid_resolution')
    origin = grid['origin']
    ox, oy = number(origin['position']['x']), number(origin['position']['y'])
    q = origin['orientation']
    qx,qy,qz,qw = (number(q[k]) for k in ('x','y','z','w'))
    if abs(qx)>1e-5 or abs(qy)>1e-5 or abs(sum(v*v for v in (qx,qy,qz,qw))-1)>1e-3:
        raise ValueError('grid_requires_valid_planar_origin')
    yaw = math.atan2(2*qw*qz,1-2*qz*qz)
    # Saved-map selection never projects the current /map onto another map.
    if robot_map:
        native = robot_map.get('origin') or {}
        if ((width,height) != (robot_map.get('w'),robot_map.get('h'))
                or abs(resolution-number(robot_map.get('resolution'))) > 1e-6
                or abs(ox-number(native.get('x'))) > 1e-4 or abs(oy-number(native.get('y'))) > 1e-4):
            return [], 'occupancy_grid_map_geometry_mismatch'
    # Unknown (-1/255) stays blank. Show known low-occupancy evidence as a
    # floor, not as obstacles; reserve an independent budget for occupied cells.
    counts = [sum(0 <= v < 50 for v in raw),sum(50 <= v <= 100 for v in raw)]
    steps = [max(1,math.ceil(count/budget)) for count,budget in zip(counts,(30000,30000))]
    seen = [0,0]
    c,s = math.cos(yaw),math.sin(yaw)
    points = []
    for i,value in enumerate(raw):
        if value > 100:
            continue
        layer = int(value >= 50)
        seen[layer] += 1
        if (seen[layer]-1) % steps[layer]:
            continue
        x,y = (i%width+.5)*resolution,(i//width+.5)*resolution
        # Display height separates floor from occupancy in the existing
        # height-colour renderer; it is not measured obstacle elevation.
        points.append((ox+c*x-s*y,oy+s*x+c*y,.20 if layer else -.03))
    return points, None


def map_geometry(robot_map, grid=None):
    points, error = [], None
    boundary = None
    if robot_map:
        try:
            points, error = grid_points(grid, robot_map)
        except (ValueError, KeyError, TypeError, OSError) as exc:
            error = type(exc).__name__ + ': invalid_occupancy_grid'
        try:
            origin = robot_map['origin']
            x = number(origin['x'])
            y = number(origin['y'])
            resolution = number(robot_map['resolution'])
            width, height = number(robot_map['w'])*resolution, number(robot_map['h'])*resolution
            if min(width, height, resolution) <= 0:
                raise ValueError('invalid_map_bounds')
            boundary = [x, y, width, height]
            corners = [{'x':x,'y':y}, {'x':x+width,'y':y},
                       {'x':x+width,'y':y+height}, {'x':x,'y':y+height}]
            for i in range(4):
                points += line(corners[i], corners[(i+1)%4], .12)
        except (KeyError, ValueError, TypeError):
            pass
    return points, boundary, error or (None if robot_map else 'no_active_or_selected_map')


def payload(snapshot, pose, trajectory, geometry):
    robot_map = snapshot.get('map') or {}
    uuid = robot_map.get('uuid')
    valid_pose = bool(uuid and uuid == snapshot.get('active_map_uuid') and pose.get('available')
                      and pose.get('map_uuid') == uuid)
    robot = {'x':0., 'y':0., 'yaw':0., 'pose_available':False}
    if valid_pose:
        try:
            native = pose['pose']
            robot = {'x':number(native['position']['x']), 'y':number(native['position']['y']),
                     'yaw':display_yaw(native['rotation']), 'pose_available':True}
        except (KeyError, ValueError, TypeError):
            pass
    tags = []
    for source, entries in (('factory', robot_map.get('markers') or []), ('jetson_driver', snapshot.get('tags') or [])):
        for tag in entries[:1000]:
            try:
                tags.append({'id':tag.get('id'), 'name':tag.get('name',''), 'source':source,
                             'x':number(tag['position']['x']), 'y':number(tag['position']['y']),
                             'yaw':display_yaw(tag.get('rotation',0))})
            except (KeyError, TypeError, ValueError):
                continue
    if robot['pose_available'] and (not trajectory or math.hypot(robot['x']-trajectory[-1][0], robot['y']-trajectory[-1][1]) > .02):
        trajectory.append((robot['x'], robot['y']))
    base, boundary, grid_error = geometry
    points = list(base)
    artifacts = {'walls':robot_map.get('virtual_walls') or [], 'tracks':[], 'areas':{}, 'pois':tags}
    for wall in artifacts['walls'][:1000]:
        try:
            points += line(wall['start'],wall['end'],.20)
        except (KeyError, TypeError, ValueError):
            continue
    markers=tag_points(tags)
    trail=[(x,y,.16) for x,y in trajectory]
    budget=MAX_POINTS-len(markers)-len(trail)
    points = points[::max(1, math.ceil(len(points)/budget))] + markers + trail
    meta = {'version':3, 'active_map':robot_map.get('name'), 'map_uuid':uuid,
            'native_rotation_unit':'deg', 'display_yaw_unit':'rad',
            'runtime_active_map_uuid':snapshot.get('active_map_uuid'), 'maps':snapshot.get('maps',[]),
            'tags':tags, 'robot':robot, 'boundary':boundary, 'artifacts':artifacts,
            'trajectory_points':len(trajectory), 'grid_available':grid_error is None,
            'tag_points':len(markers),
            'grid_points':sum(point[2] in (-.03,.20) for point in base),
            'grid_floor_points':sum(point[2] == -.03 for point in base),
            'grid_occupied_points':sum(point[2] == .20 for point in base),
            'grid_height_semantics':'display_layers_not_measured_elevation',
            'grid_error':grid_error, 'grid_association':'active_map_and_geometry', 'grid_alignment_validated':False,
            'grid_source':snapshot.get('grid_source'),
            'laser_points':0, 'head_cloud_points':0}
    # Renderer maps (x,y) -> (X,-Z), then rotates its +X cone by -wire_yaw.
    # Sending -map_yaw makes that cone match the tag arrow's map direction.
    raw = struct.pack('<fffBI',robot['x'],robot['y'],-robot['yaw'],7,len(points))
    raw += b''.join(struct.pack('<fff',*point) for point in points)
    metadata = json.dumps(meta,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode()
    return raw + struct.pack('<I',len(metadata)) + metadata, meta


class SpatialMapPlugin:
    def __init__(self, namespace, worker, ros2):
        self.worker, self.ros2 = worker, ros2
        self.topic = f'/{namespace}/controlled_spatial/map'
        self.namespace = namespace
        self.lock = threading.RLock()
        self.event = threading.Event()
        self.thread = self.node = self.publisher = None
        self.selected = None
        self.revision = 0
        self.trajectory = deque(maxlen=400)
        self.latest, self.error = None, None

    def get_tool(self):
        return tool('spatial_map','actuator','Y1地图、点位、当前定位和轨迹可视化；选择地图仅影响显示，不切换机器人地图。',
                    action_schema({'start':([], '开启地图可视化。'), 'stop':([], '停止显示流。'),
                                   'info':([], '读取显示状态及栅格可用性。'),
                                   'list_maps':([], '列出现有地图。'),
                                   'select_map':(['map_name'], '选择已有唯一地图名显示；空值恢复跟随活动地图。'),
                                   'clear_trajectory':([], '清除本次显示轨迹，不修改原厂地图。')},
                                  {'map_name':{'type':'string','maxLength':128,
                                               'description':'list_maps返回的唯一地图名，1–128字符；留空跟随当前活动地图。'}}),
                    topic_out=[{'topic':self.topic,'format':'sensor/mapping'}])

    def start(self):
        return {'state':'idle'}

    def stop(self):
        self.event.set()
        if self.thread:
            self.thread.join(timeout=2)
            if self.thread.is_alive():
                return {'state':'error','error':'map_reader_still_stopping'}
        return {'state':'idle'}

    def dispatch(self, action, args):
        try:
            if action == 'stop':
                return self.stop()
            with self.lock:
                if action == 'list_maps':
                    return self.worker.call('spatial.list_maps')
                if action == 'select_map':
                    name = args.get('map_name')
                    if name is not None and (not isinstance(name,str) or len(name)>128):
                        raise ValueError('invalid_map_name')
                    self.selected = self.worker.call('spatial.resolve_map',map_name=name)['map_uuid'] if name else None
                    self.revision += 1
                    self.trajectory.clear()
                    self.latest = None
                elif action == 'clear_trajectory':
                    self.trajectory.clear()
                elif action == 'start':
                    if self.thread and self.thread.is_alive():
                        if self.event.is_set():
                            raise RuntimeError('map_reader_still_stopping')
                    else:
                        if self.node is None:
                            from rclpy.node import Node
                            from std_msgs.msg import UInt8MultiArray
                            node = Node('cruzr_y1_spatial_map',namespace=self.namespace,context=self.ros2.ctx_core)
                            try:
                                self.ros2.executor_core.add_node(node)
                                publisher = node.create_publisher(UInt8MultiArray,self.topic,1)
                            except Exception:
                                self.ros2.executor_core.remove_node(node)
                                node.destroy_node()
                                raise
                            self.node, self.publisher = node, publisher
                        self.event = threading.Event()
                        self.error = None
                        self.thread = threading.Thread(target=self._poll,daemon=True,name='cruzr-spatial-map')
                        self.thread.start()
                elif action != 'info':
                    raise ValueError('unknown_action')
                return {'state':'error' if self.error else 'running' if self.thread and self.thread.is_alive() else 'idle',
                        'error':self.error, 'selected_map_uuid':self.selected, 'latest':self.latest,
                        'topic_out':[{'topic':self.topic,'format':'sensor/mapping'}]}
        except Exception as exc:
            return {'state':'error','error':str(exc)}

    def _poll(self):
        snapshot = {}
        refreshed = 0
        signature = None
        geometry = ([],None,'loading')
        bound_uuid, last_grid_sequence = None, None
        while not self.event.is_set():
            try:
                with self.lock:
                    selected, revision = self.selected, self.revision
                if time.monotonic()-refreshed >= 2 or signature is None or revision != signature[0]:
                    snapshot = self.worker.call('spatial.visual_map',map_uuid=selected)
                    current = (revision,(snapshot.get('map') or {}).get('uuid'))
                    grid = self.worker.call('mapping.grid')
                    snapshot['grid_source'] = {k:grid.get(k) for k in ('header','timing','sequence','receive_age_s','source_state')}
                    active = snapshot.get('active_map_uuid')
                    sequence = grid.get('sequence')
                    map_uuid = (snapshot.get('map') or {}).get('uuid')
                    usable = bool(active and map_uuid == active and sequence is not None)
                    # After a map switch require a new grid reception as well
                    # as matching dimensions/origin; do not relabel old pixels.
                    if active != bound_uuid and sequence == last_grid_sequence:
                        usable = False
                    if usable:
                        bound_uuid, last_grid_sequence = active, sequence
                    if not usable or grid.get('source_state')!='running':
                        if map_uuid:
                            try:
                                saved=self.worker.call('spatial.saved_grid',map_uuid=map_uuid)
                                if saved.get('map_uuid')!=map_uuid:
                                    raise ValueError('saved_grid_uuid_mismatch')
                                grid,usable=saved,True
                                snapshot['grid_source']={'source':'factory_saved_png','map_uuid':map_uuid}
                            except Exception as exc:
                                snapshot['grid_source']['saved_grid_error']=str(exc)[:160]
                    new_geometry = map_geometry(snapshot.get('map'), grid if usable else None)
                    with self.lock:
                        if revision != self.revision:
                            continue
                        if current != signature:
                            self.trajectory.clear()
                        signature, geometry = current, new_geometry
                    refreshed = time.monotonic()
                pose = self.worker.call('spatial.get_pose')
                with self.lock:
                    if revision != self.revision or self.event.is_set():
                        continue
                    raw, metadata = payload(snapshot,pose,self.trajectory,geometry)
                    from std_msgs.msg import UInt8MultiArray
                    msg = UInt8MultiArray()
                    msg.data = array('B',raw)
                    self.publisher.publish(msg)
                    self.latest, self.error = metadata, None
            except Exception as exc:
                with self.lock:
                    self.latest, self.error = None, str(exc)[:200]
            self.event.wait(.5)
