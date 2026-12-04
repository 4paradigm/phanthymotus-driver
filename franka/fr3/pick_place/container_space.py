"""Choose an above-rim drop point, allowing overlap with existing contents.

Fit the held outline through the opening, then rank candidates by observed
pile height, distance to centre and recent releases. Floor vacancies and
release history never act as hard packing constraints.
"""
import copy
import math
import time
import numpy as np
from .geometry import transform

GRID_MM = 3.
FLOOR_TOLERANCE_MM = 6.


class ContainerSpaceError(ValueError):
    def __init__(self, code, message, diagnostics):
        super().__init__(code + ': ' + message)
        self.diagnostics = diagnostics


def _polygon(points, name):
    value = np.asarray(points, dtype=float)
    if value.ndim != 2 or value.shape[1] != 3 or len(value) < 3 or not np.isfinite(value).all():
        raise ValueError('CONTAINER_SPACE: invalid ' + name)
    return value


def _same_container(previous, boundary, normal, height):
    if not previous:
        return False
    old = np.asarray(previous['boundary_base_mm'])
    return (np.asarray(previous['normal']) @ normal > math.cos(math.radians(3))
            and abs(previous['rim_height_mm']-height) < 8
            and np.linalg.norm(old.mean(axis=0)-boundary.mean(axis=0)) < 15
            and max(np.min(np.linalg.norm(old[:,None]-boundary[None,:],axis=2),axis=0).max(),
                    np.min(np.linalg.norm(old[:,None]-boundary[None,:],axis=2),axis=1).max()) < 15)


def select(observation, scene, handeye, geometry, *, depth, rotation_deg=0., previous=None):
    import cv2
    from scipy.ndimage import distance_transform_edt, maximum_filter

    boundary = _polygon(geometry.get('opening_boundary_base_mm'), 'opening boundary')
    normal = np.asarray(scene['table_normal_base'],dtype=float)
    table = np.asarray(scene['table_point_base_mm'],dtype=float)
    if not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal),1.,atol=.001):
        raise ValueError('CONTAINER_SPACE: invalid table normal')
    metadata = observation['metadata']
    camera = transform(np.asarray(metadata['O_T_EE']).reshape(4,4,order='F'),'O_T_EE') @ transform(handeye['EE_T_camera'],'EE_T_camera')
    right = camera[:3,0] - normal*(camera[:3,0]@normal)
    right /= np.linalg.norm(right)
    axes = np.column_stack((right,np.cross(normal,right)))
    polygon = (boundary-table)@axes
    low = polygon.min(axis=0)-2*GRID_MM
    shape = np.ceil((polygon.max(axis=0)-low)/GRID_MM).astype(int)+3
    if np.any(shape<5) or np.any(shape>400):
        raise ValueError('CONTAINER_SPACE: unsupported opening size')
    size = tuple(shape[::-1])
    interior = np.zeros(size,np.uint8)
    cv2.fillPoly(interior,[np.rint((polygon-low)/GRID_MM).astype(np.int32)],1)
    bx,by,bw,bh = geometry['bbox']
    yy,xx = np.mgrid[by:by+bh,bx:bx+bw]
    d = np.asarray(depth)[yy,xx]
    good = (d>100)&(d<2000)
    intr = metadata['calibration']['rgb_intrinsics']
    z = d[good].astype(float)/1000
    points = np.column_stack(((xx[good]-intr['ppx'])*z/intr['fx'],
                              (yy[good]-intr['ppy'])*z/intr['fy'],z))
    points = (points@camera[:3,:3].T+camera[:3,3])*1000
    cells = np.rint(((points-table)@axes-low)/GRID_MM).astype(int)
    heights = (points-table)@normal
    bounded = (cells>=0).all(axis=1)&(cells<shape).all(axis=1)
    within = np.flatnonzero(bounded)
    within = within[interior[cells[within,1],cells[within,0]]>0]
    if np.any(heights[within]>=600):
        raise ValueError('CONTAINER_SPACE_HEIGHT: observed obstacle is outside supported height range')
    use = bounded&np.isfinite(heights)&(heights>=-10)&(heights<600)
    cells, heights = cells[use], heights[use]
    top = np.full(size,-np.inf)
    np.maximum.at(top,(cells[:,1],cells[:,0]),heights)
    known = np.isfinite(top)&(interior>0)
    if known.sum()<30:
        raise ValueError('CONTAINER_SPACE_DEPTH: insufficient interior depth; do not use table mode')
    rim = geometry['measured_rim_height_mm']
    old = copy.deepcopy(previous) if _same_container(previous,boundary,normal,rim) else {}
    values = top[known]
    upper = float(max(rim,values.max()))
    # Floor height remains diagnostic only. Covered floor is not a drop failure.
    floor = None
    if old.get('floor_point_base_mm') is not None:
        floor = float((np.asarray(old['floor_point_base_mm'])-table)@normal)
    else:
        bottom = values[(values>=-5)&(values<rim-10)]
        hist,edges = np.histogram(bottom,bins=np.arange(-6,601,2))
        support = np.convolve(hist,np.ones(5),mode='same')
        peaks = np.flatnonzero((support>=max(15,.04*len(values)))&(hist>=3))
        if len(peaks):
            floor = float(np.median(bottom[np.abs(bottom-(edges[peaks[0]]+1))<=5]))
    distance, nearest = distance_transform_edt(~known,return_indices=True)
    sampled = top[tuple(nearest)]
    reliable = (interior>0)&(distance<=math.sqrt(2)+.01)
    free = reliable&(np.abs(sampled-floor)<=FLOOR_TOLERANCE_MM) if floor is not None else None
    occupied = reliable&(sampled>floor+FLOOR_TOLERANCE_MM) if floor is not None else None
    centre = np.asarray(scene['centre_base_mm'],dtype=float)
    if 'footprint_base_mm' in scene:
        offsets = _polygon(scene['footprint_base_mm'],'object footprint')-centre
    else:
        radius = float(scene['diameter_mm'])/2
        angles = np.linspace(0,2*np.pi,32,endpoint=False)
        offsets = (np.column_stack((np.cos(angles),np.sin(angles)))*radius)@axes.T
    angle = -math.radians(rotation_deg)
    turned = (offsets*math.cos(angle)+np.cross(normal,offsets)*math.sin(angle)
              + np.outer(offsets@normal,normal)*(1-math.cos(angle)))
    footprint = cv2.convexHull((turned@axes).astype(np.float32))[:,0,:]
    radius_cells = int(np.ceil(np.max(np.linalg.norm(footprint,axis=1))/GRID_MM))+5
    if radius_cells>150:
        raise ValueError('CONTAINER_SPACE: unsupported object footprint size')
    body = np.zeros((2*radius_cells+1,)*2,np.uint8)
    cv2.fillPoly(body,[np.rint(footprint/GRID_MM+radius_cells).astype(np.int32)],1)
    # Only the opening boundary constrains feasibility; contents may overlap.
    feasible = cv2.erode(interior,body,borderType=cv2.BORDER_CONSTANT,borderValue=0)>0
    rows,columns = np.nonzero(feasible)
    candidates = low+np.column_stack((columns,rows))*GRID_MM
    contour = polygon.astype(np.float32).reshape(-1,1,2)
    clearances = np.array([cv2.pointPolygonTest(contour,tuple(p),True) for p in candidates])
    fits = clearances>=float(scene['diameter_mm'])/2
    candidates,rows,columns,clearances = candidates[fits],rows[fits],columns[fits],clearances[fits]
    # Legacy reservations migrate to soft history; none becomes a forbidden zone.
    history = old.get('release_history',old.get('reservations',[]))[-4:]
    diagnostics = dict(interior_depth_coverage=float(reliable[interior>0].mean()),
        directly_measured_fraction=float(known.sum()/interior.sum()),interior_cells=int(interior.sum()),
        free_cells=int(free.sum()) if free is not None else None,
        occupied_cells=int(occupied.sum()) if occupied is not None else None,
        reserved_slots_before=len(old.get('reservations',[])),reserved_slots=0,reclaimed_slots=0,
        recent_release_count=len(history),reservation_checks=[],floor_height_mm=floor,
        observed_height_range_mm=[float(values.min()),float(values.max())],
        object_footprint_size_mm=np.ptp(footprint,axis=0).tolist(),opening_size_mm=np.ptp(polygon,axis=0).tolist(),
        footprint_margin_mm=0.,free_candidate_count=len(rows),
        candidate_basis='opening_fit_only',floor_free_space_required=False,projection_overlap_allowed=True)
    if not len(rows):
        raise ContainerSpaceError('CONTAINER_NO_SPACE',
            'object footprint cannot pass the measured opening with rim clearance; '
            'this is not a floor-vacancy or physically-full test; do not use table mode',diagnostics)
    desired = (np.asarray(geometry['opening_point_base_mm'])-table)@axes
    # Missing cells influence ranking only; they cannot veto an opening-fit point.
    ranking_heights = np.where(known,top,upper)
    local_top = maximum_filter(ranking_heights,footprint=body,mode='constant',cval=upper)[rows,columns]
    history_cost = np.zeros(len(candidates))
    sigma = max(10.,min(25.,float(np.max(np.linalg.norm(footprint,axis=1)))*.65))
    for age,record in enumerate(reversed(history)):
        if isinstance(record,dict) and 'point_base_mm' in record:
            recent = np.asarray(record['point_base_mm'])
        else:
            raw = record['footprint_base_mm'] if isinstance(record,dict) else record
            recent = _polygon(raw,'release footprint').mean(axis=0)
        xy = (recent-table)@axes
        squared = np.sum((candidates-xy)**2,axis=1)
        history_cost += 20.*(.6**age)*np.exp(-squared/(2*sigma**2))
    centre_cost = .4*np.linalg.norm(candidates-desired,axis=1)
    score = .8*local_top+centre_cost+history_cost
    index = int(np.argmin(score));chosen = candidates[index]
    diagnostics.update(selected_ranking_height_mm=float(local_top[index]),
        selected_history_penalty_mm=float(history_cost[index]),selected_centre_distance_mm=float(np.linalg.norm(chosen-desired)))
    rim_origin = np.asarray(geometry['rim_plane_point_base_mm'])
    rim_normal = np.asarray(geometry['rim_plane_normal_base'])
    point = table+axes@chosen
    point += normal*((rim_origin-point)@rim_normal/(normal@rim_normal))
    local = (point/1000-camera[:3,3])@camera[:3,:3]
    pixel = [int(round(intr['fx']*local[0]/local[2]+intr['ppx'])),int(round(intr['fy']*local[1]/local[2]+intr['ppy']))]
    result = dict(geometry,opening_point_base_mm=point.tolist(),opening_clearance_mm=float(clearances[index]),
        opening_center_pixel=geometry['opening_pixel'],opening_pixel=pixel,placement_policy='above_rim_drop',
        floor_height_mm=floor,contents_upper_height_mm=upper,interior_depth_coverage=float(reliable[interior>0].mean()),
        occupied_fraction=float(occupied.sum()/interior.sum()) if occupied is not None else None,
        reserved_slots=0,recent_release_count=len(history),free_candidate_count=len(candidates),grid_mm=GRID_MM,
        footprint_margin_mm=0.,reclaimed_slots=0,space_diagnostics=diagnostics,
        selected_footprint_base_mm=(point+footprint@axes.T).tolist())
    state = dict(boundary_base_mm=boundary.tolist(),normal=normal.tolist(),rim_height_mm=rim,floor_height_mm=floor,
        floor_point_base_mm=(table+normal*floor).tolist() if floor is not None else None,
        observation_id=metadata.get('observation_id',observation.get('result',{}).get('observation_id')),
        release_history=history)
    return result,state


def reserve(state, geometry):
    """Record a confirmed release as a soft preference, never a packing ban."""
    value = copy.deepcopy(state)
    history = value.setdefault('release_history',[])
    history.append(dict(point_base_mm=geometry['opening_point_base_mm'],
        footprint_base_mm=geometry['selected_footprint_base_mm'],released_at=time.time(),observation_id=state.get('observation_id')))
    value['release_history'] = history[-4:]
    return value
