"""Static RGB-D local obstacle columns and swept solid-hand validation.

Conservative local model, not a whole-arm/dynamic-scene collision planner.
All lengths are metres. Only observed object geometry is an obstacle.
Missing depth, occluded space and space outside the image add no obstacles.
"""
import math
import numpy as np

STAGES = ('approach', 'descend', 'miss_retreat', 'lift')
CELL = .003
MARGIN = .008
NEIGHBOUR_MARGIN = .001
RADIUS = .20
TARGET_SURFACE_DISTANCE = .003


def _transient_near_returns(depth, comparison_depths):
    """Reject unsupported returns only when two frames show farther surfaces."""
    transient = np.zeros(depth.shape, dtype=bool)
    if len(comparison_depths) != 2:
        return transient
    valid = (depth > 100) & (depth < 2000)
    a, b = comparison_depths
    if a.shape != depth.shape or b.shape != depth.shape:
        return transient
    reference = depth.astype(np.int32)
    a, b = (frame.astype(np.int32) for frame in (a, b))
    suspect = (valid & (a > reference+10) & (b > reference+10)
               & (a < 2000) & (b < 2000) & (np.abs(a-b) <= 10))
    y, x = np.nonzero(suspect)
    padded = np.pad(reference, 1)
    supported = np.zeros(len(y), dtype=bool)
    for dy, dx in ((-1,-1), (-1,0), (-1,1), (0,-1), (0,1), (1,-1), (1,0), (1,1)):
        supported |= np.abs(padded[y+1+dy,x+1+dx]-reference[y,x]) <= 8
    transient[y, x] = ~supported
    return transient


def _target_pixel_support(observation, scene, depth, y, x):
    """Recover adjacent full-resolution points omitted by the 2x2 sampling."""
    pixels, target = scene.get('visible_surface_pixels'), scene.get('target_pixel')
    matches = [] if pixels is None or target is None else [
        box for box in observation.get('object_boxes', ())
        if abs((box['position'][0]+1)*depth.shape[1]/2-target[0]) <= 3
        and abs((box['position'][1]+1)*depth.shape[0]/2-target[1]) <= 3]
    if not matches:
        return None
    left, top, right, bottom = max(matches, key=lambda box: box['confidence'])['bbox']
    if right > depth.shape[1] or bottom > depth.shape[0]:
        return None
    pixels = np.asarray(pixels)
    source = np.zeros(depth.shape, dtype=bool)
    source[pixels[:, 1], pixels[:, 0]] = True
    parent_y, parent_x = y-y%2, x-x%2
    difference = depth[y, x].astype(np.int32)-depth[parent_y, parent_x]
    return (source[parent_y, parent_x] & (np.abs(difference) <= 3)
            & (x >= left-2) & (x <= right+2) & (y >= top-2) & (y <= bottom+2))


def build(observation, scene, handeye, depth, boxes):
    from .alignment import decode_depth
    from .geometry import transform
    intr = observation['metadata']['calibration']['rgb_intrinsics']
    ee = transform(np.asarray(observation['metadata']['O_T_EE']).reshape(4,4,order='F'), 'O_T_EE')
    camera = ee @ transform(handeye['EE_T_camera'], 'EE_T_camera')
    comparisons = [decode_depth(value, depth.shape[1], depth.shape[0])
                   for value in observation.get('comparison_depth_zlib', ())]
    transient = _transient_near_returns(depth, comparisons)
    yy, xx = np.nonzero((depth > 100) & (depth < 2000) & ~transient)
    target_pixels = _target_pixel_support(observation, scene, depth, yy, xx)
    z = depth[yy,xx].astype(float)/1000
    if any(intr['coeffs']):
        import pyrealsense2 as rs
        optics = rs.intrinsics()
        for key in ('width','height','fx','fy','ppx','ppy','coeffs'): setattr(optics,key,intr[key])
        optics.model = getattr(rs.distortion,intr['model'].rsplit('.',1)[-1])
        points = np.array([rs.rs2_deproject_pixel_to_point(optics,[float(x),float(y)],float(d))
                           for x,y,d in zip(xx,yy,z)])
    else:
        points = np.column_stack(((xx-intr['ppx'])*z/intr['fx'], (yy-intr['ppy'])*z/intr['fy'],z))
    points = points @ camera[:3,:3].T + camera[:3,3]
    # Robot returns are not scene obstacles. Do not fill their occluded space.
    self_mask = np.zeros(len(points), bool)
    solids = []
    for box in boxes:
        axes = ee[:3,:3] @ np.asarray(box['axes'])
        centre = ee[:3,:3] @ np.asarray(box['center']) + ee[:3,3]
        half = np.asarray(box['half']) + .004
        solids.append((axes, centre, half))
    if solids:
        # Enclose every padded hand box before applying the original oriented
        # tests. The epsilon includes boundary points under floating-point rotation.
        extents = [np.abs(np.linalg.inv(axes.T)) @ half + 1e-8 for axes, _, half in solids]
        centres = np.array([centre for _, centre, _ in solids])
        low = (centres - extents).min(axis=0)
        high = (centres + extents).max(axis=0)
        nearby = np.flatnonzero(np.all((points >= low) & (points <= high), axis=1))
        if nearby.size:
            subset = points[nearby]
            masked = np.zeros(len(subset), bool)
            for axes, centre, half in solids:
                masked |= np.all(np.abs((subset-centre) @ axes) <= half, axis=1)
            self_mask[nearby] = masked
    target_pixels = target_pixels[~self_mask] if target_pixels is not None else None
    field = from_points(points[~self_mask], scene, target_pixels=target_pixels)
    field['diagnostics']['self_returns_removed'] = int(self_mask.sum())
    field['diagnostics']['comparison_frames'] = len(comparisons)
    field['diagnostics']['transient_depth_returns_removed'] = int(transient.sum())
    return field


def from_points(points, scene, *, target_pixels=None):
    """Build a table-aligned height map with solid, downward-extruded columns."""
    from scipy.spatial import ConvexHull
    table = np.asarray(scene['table_point_base_mm'],float)/1000
    normal = np.asarray(scene['table_normal_base'],float)
    target = np.asarray(scene['centre_base_mm'],float)/1000
    if not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal),1,atol=.001):
        raise ValueError('GRASP_SCENE_DEPTH: invalid table normal')
    x = np.cross(normal,[0.,0.,1.])
    if np.linalg.norm(x)<.1: x = np.cross(normal,[0.,1.,0.])
    x /= np.linalg.norm(x)
    axes = np.column_stack((x,np.cross(normal,x),normal))
    origin = target-normal*((target-table)@normal)
    points = np.asarray(points,float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('GRASP_SCENE_DEPTH: invalid point cloud')
    local = (points-origin)@axes
    count = int(math.ceil(2*RADIUS/CELL))
    # Observe a local square around the target. Outside this map adds no obstacles.
    index = np.floor((local[:,:2]+RADIUS)/CELL).astype(int)
    use = np.all((index>=0)&(index<count),axis=1)&(local[:,2]>=-.006)
    local,index = local[use],index[use]
    height = np.full(count*count,-np.inf)
    keys = index[:,0]*count+index[:,1]
    np.maximum.at(height,keys,local[:,2])
    # Assign individual depth returns before rasterising. In particular, a
    # target-edge point must not turn a whole mixed grid cell into a neighbour.
    source_top = float(scene['height_mm'])/1000
    raised_points = local[:,2]>.008
    source_surface = scene.get('visible_surface_base_mm')
    if source_surface:
        from scipy.spatial import cKDTree
        surface=np.asarray(source_surface,float)/1000
        if surface.ndim!=2 or surface.shape[1]!=3 or not np.isfinite(surface).all():
            raise ValueError('GRASP_SCENE_DEPTH: invalid selected target surface')
        distance=np.full(len(local),np.inf)
        distance[raised_points]=cKDTree(surface).query(
            local[raised_points]@axes.T+origin,distance_upper_bound=TARGET_SURFACE_DISTANCE)[0]
        belongs=distance<=TARGET_SURFACE_DISTANCE
        if target_pixels is not None:
            belongs |= target_pixels[use]
        ownership='observed_target_surface'
    else:
        # Analytic/offline scenes without the segmented surface retain their
        # original footprint test, now per point rather than per whole cell.
        footprint=scene.get('footprint_base_mm')
        if footprint is not None:
            footprint=(np.asarray(footprint)/1000-origin)@axes
            hull=ConvexHull(footprint[:,:2])
            belongs=np.all(local[:,:2]@hull.equations[:,:2].T+hull.equations[:,2]<=0,axis=1)
        else:
            belongs=np.linalg.norm(local[:,:2],axis=1)<=scene['diameter_mm']/2000
        ownership='target_footprint'
    selected_points=raised_points&belongs&(local[:,2]<=source_top+.008)
    neighbour_points=raised_points&~selected_points
    source_support=int(selected_points.sum())
    if source_support<10:
        raise ValueError('GRASP_SCENE_DEPTH: target footprint lacks reliable depth')
    # Keep both categories in the same cell when a real neighbour is present.
    # Never use a majority vote or delete all geometry around the source.
    target_height=np.full(count*count,-np.inf)
    neighbour_height=np.full(count*count,-np.inf)
    np.maximum.at(target_height,keys[selected_points],local[selected_points,2])
    np.maximum.at(neighbour_height,keys[neighbour_points],local[neighbour_points,2])
    selected=np.isfinite(target_height)
    raised=np.isfinite(neighbour_height)
    known=np.isfinite(height)
    centres,halves,kinds=[],[],[]
    for cell_heights,active,kind in ((neighbour_height,raised,0),(target_height,selected,2)):
        flat=np.flatnonzero(active)
        tops=cell_heights[active]+.004
        if kind==2: tops=np.maximum(tops,source_top+.004)
        xy=np.column_stack(((flat//count+.5)*CELL-RADIUS,(flat%count+.5)*CELL-RADIUS))
        xyz=np.column_stack((xy,tops/2))
        centres.extend((xyz@axes.T+origin).tolist())
        halves.extend(np.column_stack((np.full((len(xyz),2),CELL/2),tops/2)).tolist())
        kinds.extend([kind]*len(xyz))
    return dict(axes=axes.tolist(),origin=origin.tolist(),centres=centres,
                half=halves,kinds=kinds,margin=MARGIN,
                diagnostics=dict(cell_mm=CELL*1000,margin_mm=MARGIN*1000,neighbour_margin_mm=NEIGHBOUR_MARGIN*1000,wall_margin_mm=NEIGHBOUR_MARGIN*1000,radius_mm=RADIUS*1000,
                    obstacle_columns=int(raised.sum()),unknown_columns=0,
                    unmeasured_cells_ignored=int((~known).sum()),
                    unknown_space_policy='ignore',obstacle_policy='observed_depth_only',
                    target_columns=int(selected.sum()),source_support=source_support,
                    target_ownership=ownership,target_surface_distance_mm=TARGET_SURFACE_DISTANCE*1000,
                    mixed_object_cells=int((selected&raised).sum()),snapshot_only=True))



def add_container_walls(field, geometry):
    """Extrude the measured band between the outer silhouette and usable opening.

    The source guard already sweeps solids in this table-aligned frame. Keep the
    container wall even where the aligned depth map missed a thin cardboard lip.
    """
    import cv2
    axes = np.asarray(field['axes'])
    origin = np.asarray(field['origin'])
    height = (geometry['measured_rim_height_mm'] + geometry['rim_height_allowance_mm']) / 1000
    polygons = []
    for key in ('outer_boundary_base_mm', 'opening_boundary_base_mm'):
        points = np.asarray(geometry[key], dtype=float) / 1000
        if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3 or not np.isfinite(points).all():
            raise ValueError('CONTAINER_GEOMETRY: invalid container wall outline')
        polygons.append(((points - origin) @ axes)[:, :2])

    xy = np.vstack(polygons)
    lower = np.floor(xy.min(axis=0) / CELL) * CELL - 2 * CELL
    width, rows = np.ceil((xy.max(axis=0) - lower) / CELL).astype(int) + 3
    mask = np.zeros((rows, width), dtype=np.uint8)
    outer, inner = [np.rint((polygon - lower) / CELL).astype(np.int32) for polygon in polygons]
    cv2.fillPoly(mask, [outer], 1)
    cv2.fillPoly(mask, [inner], 0)
    # Include both quantized boundaries, even when the measured band is sub-cell.
    cv2.polylines(mask, [inner, outer], True, 1, 1)
    y, x = np.nonzero(mask)
    centres = np.column_stack((lower[0] + x * CELL, lower[1] + y * CELL,
                               np.full(len(x), height / 2)))
    field['centres'].extend((centres @ axes.T + origin).tolist())
    field['half'].extend([[CELL / 2, CELL / 2, height / 2]] * len(x))
    field['kinds'].extend([3] * len(x))
    field['diagnostics']['container_wall_columns'] = len(x)
    field['diagnostics']['container_wall_top_mm'] = height * 1000


class Guard:
    def __init__(self, field, boxes):
        self.field,self.boxes = field,boxes
        self.axes = np.asarray(field['axes'],float)
        self.centres = np.asarray(field['centres'],float).reshape(-1,3)
        self.half = np.asarray(field['half'],float).reshape(-1,3)
        self.kinds = np.asarray(field['kinds'])
        if (not np.isfinite(self.centres).all() or not np.isfinite(self.half).all()
                or np.any(self.half<0) or len(self.kinds)!=len(self.centres)
                or not np.isfinite(field['margin']) or field['margin']<MARGIN
                or not np.isfinite(self.axes).all()
                or not np.allclose(self.axes.T@self.axes,np.eye(3),atol=1e-5)):
            raise ValueError('GRASP_SCENE_DEPTH: invalid obstacle geometry')
        # Legacy unknown-volume entries are ignored as well; observed solids remain.
        observed = self.kinds!=1
        self.centres,self.half,self.kinds = self.centres[observed],self.half[observed],self.kinds[observed]

        self.margins = np.where(np.isin(self.kinds, (0, 3)), NEIGHBOUR_MARGIN, field['margin'])

    def clearance(self, ee, cap=.04):
        """Lower bound on solid-to-solid distance using all 15 separating axes."""
        ee=np.asarray(ee,float)
        if (ee.shape!=(4,4) or not np.isfinite(ee).all()
                or not np.allclose(ee[:3,:3].T@ee[:3,:3],np.eye(3),atol=1e-4)):
            raise ValueError('GRASP_SCENE_DEPTH: invalid measured/planned tool pose')
        minimum,reason = cap,'obstacle'
        self.last_contact = None
        for part,box in enumerate(self.boxes):
            centre = ee[:3,:3]@np.asarray(box['center'])+ee[:3,3]
            a = ee[:3,:3]@np.asarray(box['axes'])
            ha = np.asarray(box['half'])+self.field['margin']
            delta = self.centres-centre
            # Cheap broad phase: a separating table axis alone certifies cap.
            broad = np.abs(delta@self.axes)-(np.abs(self.axes.T@a)@ha)-self.half
            use = np.max(broad,axis=1)<minimum
            if box['kind']=='finger': use &= self.kinds!=2
            if not use.any(): continue
            axes = np.vstack((a.T,self.axes.T,np.cross(a.T[:,None,:],self.axes.T[None,:,:]).reshape(-1,3)))
            norms = np.linalg.norm(axes,axis=1)
            axes = axes[norms>1e-8]/norms[norms>1e-8,None]
            projected = np.abs(axes@a)
            ra = projected @ np.asarray(box['half']) + self.margins[use,None] * projected.sum(axis=1)
            rb = self.half[use]@np.abs(axes@self.axes).T
            gap = np.max(np.abs(delta[use]@axes.T)-ra-rb,axis=1)
            i = int(np.argmin(gap))
            if gap[i]<minimum:
                minimum = float(gap[i])
                kind = self.kinds[use][i]
                reason = {2: 'target_housing', 3: 'container_wall'}.get(kind, 'neighbour')
                obstacle = np.flatnonzero(use)[i]
                self.last_contact = dict(hand_part=box['kind'],part_index=part,
                    obstacle_centre_base_mm=(self.centres[obstacle]*1000).round(2).tolist(),
                    obstacle_size_mm=(self.half[obstacle]*2000).round(2).tolist())
        return minimum,reason

    def check(self, ee, stage):
        gap,reason = self.clearance(ee)
        if gap<=0:
            margin_mm = 1000 * (NEIGHBOUR_MARGIN if reason in ('neighbour', 'container_wall') else self.field['margin'])
            raise ValueError(f'GRASP_OBSTACLE: {reason}; hand/finger margin {margin_mm:g} mm violated during {stage}; contact={self.last_contact}')
        return gap

    def check_curve(self, model, curve, stage, check):
        # Bernstein derivative controls bound every joint velocity on this segment.
        bound = np.max(np.abs(curve.derivative().c[:,0]),axis=0).sum()
        intervals = [(float(curve.x[0]),float(curve.x[-1]),0)]
        for t in curve.x:
            check(); self.check(model.pose(curve(t)),stage)
        certified = math.inf
        while intervals:
            check()
            left,right,depth = intervals.pop()
            middle = (left+right)/2
            gap = self.check(model.pose(curve(middle)),stage)
            # 2 m bounds every FR3 joint-axis to hand-solid point lever arm.
            lower = gap-2*bound*(right-left)/2
            if lower>0:
                certified = min(certified,lower)
            elif depth>=14:
                raise ValueError(f'GRASP_CLEARANCE_UNVERIFIED: cannot certify swept hand clearance during {stage}')
            else:
                intervals.extend(((middle,right,depth+1),(left,middle,depth+1)))
        return certified
