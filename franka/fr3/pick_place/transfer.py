"""Transfer inputs and targets for FR3 MoveIt planning."""
import math
import numpy as np

from .geometry import locate, transform
from .planning import rigid, rotation


# Internal clearances, not persistent card configuration. Rim height is measured
# for each container request and has no saved/default numeric value.
def placement_settings(options):
    geometry = options.get('container_geometry')
    if not isinstance(geometry, dict):
        raise ValueError('CONTAINER_GEOMETRY: this request has no measured opening')
    height = geometry.get('measured_rim_height_mm')
    allowance = geometry.get('rim_height_allowance_mm')
    if (type(height) not in (int, float) or not math.isfinite(height) or not 10 < height < 350
            or type(allowance) not in (int, float) or not math.isfinite(allowance) or not 5 <= allowance <= 15):
        raise ValueError('CONTAINER_GEOMETRY: invalid measured rim height or uncertainty')
    return dict(basket_rim_height_mm=height, basket_height_allowance_mm=allowance,
                release_clearance_mm=3., basket_transit_clearance_mm=20.)


def basket_mode(options):
    return options.get('placement_mode', 'table') == 'container'


def number(args, name, limit=None, default=None):
    value = args.get(name, default)
    if (type(value) not in (int,float) or not math.isfinite(value)
            or (limit is not None and abs(value)>limit)):
        raise ValueError(f'{name} must be a finite number'+(f' in [-{limit}, {limit}]' if limit is not None else ''))
    return float(value)


def normalized_placement_mode(args):
    mode = args.get('placement_mode', 'table')
    if mode in ('cabinet', 'container'):
        return 'container'
    if mode != 'table':
        raise ValueError('placement_mode must be table or cabinet')
    return mode


def parameters(action, args):
    start = [number(args,k,1) for k in ('start_point_x','start_point_y')]
    angle = number(args,'rotation_deg',180,0)
    if action == 'grab_by':
        delta = [number(args,k) for k in ('delta_x','delta_y')]
        if not any(delta) and not angle:
            raise ValueError('At least one of delta_x, delta_y and rotation_deg must be nonzero')
        return dict(position=start,rotation_deg=angle,displacement_mm=delta)
    mode = normalized_placement_mode(args)
    return dict(position=start,rotation_deg=angle,placement_mode=mode,
                target_position=[number(args,k,1) for k in ('target_point_x','target_point_y')])


def image_table_axes(camera, normal):
    right = camera[:3,0]-normal*(camera[:3,0]@normal)
    if np.linalg.norm(right)<1e-6:
        raise ValueError('Observation image right is perpendicular to the table')
    right /= np.linalg.norm(right)
    down = np.cross(normal,right)
    if down@camera[:3,1]<0: down=-down
    return np.column_stack((right, down))


def destination(observation, scene, handeye, options, *, depth=None):
    normal = np.asarray(scene['table_normal_base'],dtype=float)
    table = np.asarray(scene['table_point_base_mm'])/1000
    source = np.asarray(scene['centre_base_mm'])/1000
    actual = np.asarray(observation['metadata']['O_T_EE']).reshape(4,4,order='F')
    camera = actual @ transform(handeye['EE_T_camera'],'EE_T_camera')
    basket = basket_mode(options)
    if basket and 'displacement_mm' in options:
        raise ValueError('Basket release requires grab_to and a current-image opening point')
    if 'displacement_mm' in options:
        delta = image_table_axes(camera, normal) @ np.asarray(options['displacement_mm']) / 1000
    elif basket:
        placement_settings(options)
        target = np.asarray(options['container_geometry']['opening_point_base_mm'], dtype=float)/1000
        if target.shape != (3,) or not np.isfinite(target).all():
            raise ValueError('CONTAINER_GEOMETRY: invalid opening point')
        # Keep the measured opening's lateral location, independently of Z.
        delta = target-source
        delta -= normal*(delta@normal)
    else:
        surface = locate(observation, options['target_position'], handeye, depth=depth)
        ray = np.asarray(surface['base_xyz_mm'])/1000-camera[:3,3]
        denominator = ray@normal
        if denominator>=-1e-6:
            raise ValueError('Placement ray does not point toward the table')
        target = camera[:3,3]+ray*((table-camera[:3,3])@normal/denominator)
        delta = target-(source-normal*((source-table)@normal))
    return delta


def moveit_targets(observation, pick, scene, handeye, options, *, delta=None, hand_points=None):
    """Build SDK-frame targets for remote planning without solving local IK."""
    approach, grasp, lift = np.asarray(pick['poses'], dtype=float)
    normal = np.asarray(scene['table_normal_base'], dtype=float)
    if delta is None:
        delta = destination(observation, scene, handeye, options)
    initial = grasp[:3, :3]
    final = rotation(-normal, math.radians(options['rotation_deg'])) @ initial
    pad = pick['sdk_to_pad_offset_mm'] / 1000
    grasp_centre = np.asarray(pick.get('placement_reference', grasp[:3, 3])) + pad * initial[:, 2]
    raised = lift[:3, 3] + pad * initial[:, 2] + .05 * normal
    land = grasp_centre + delta - pad * final[:, 2]
    placement = None
    if basket_mode(options):
        settings = placement_settings(options)
        table = np.asarray(scene['table_point_base_mm'], dtype=float)/1000
        points = np.asarray(hand_points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
            raise ValueError('Calibrated hand geometry is required for basket release')
        # Preserve the grasp EE-to-table height as a conservative load offset.
        # Also account for the modeled hand (including its opening sweep) and
        # the observed object's lower bound, for each candidate grasp/yaw.
        grasp_height = float((grasp[:3, 3]-table)@normal)
        hand_offset = max(0., -float(np.min((points @ final.T) @ normal)))
        centre_height = float((np.asarray(scene['centre_base_mm'])/1000-table)@normal)
        radius = float(scene['diameter_mm'])/2000
        if not math.isfinite(radius) or radius <= 0 or grasp_height < 0:
            raise ValueError('Invalid observed load/grasp height for basket release')
        object_half_height = float(scene.get('height_mm', 2*radius*1000))/2000
        load_offset = max(0., grasp_height-(centre_height-object_half_height))
        # The retained load must fit well inside the measured opening. The
        # hand itself stays above the rim under the continuous plane guard.
        available = options['container_geometry'].get('opening_clearance_mm', 0)
        if not math.isfinite(available) or available < radius*1000:
            raise ValueError('CONTAINER_GEOMETRY: opening is too small for the grasped object')
        offset = max(grasp_height, hand_offset, load_offset)
        rim_upper = (settings['basket_rim_height_mm']+settings['basket_height_allowance_mm'])/1000
        contents = options['container_geometry'].get('contents_upper_height_mm',settings['basket_rim_height_mm'])
        if type(contents) not in (int,float) or not math.isfinite(contents) or not 0 < contents < 600:
            raise ValueError('CONTAINER_SPACE: invalid observed contents height')
        guard_upper = max(rim_upper,(contents+settings['basket_height_allowance_mm'])/1000)
        # Keep a small numerical/tracking reserve above the enforced minimum;
        # an endpoint exactly on the bound cannot certify a continuous spline.
        release_height = guard_upper + settings['release_clearance_mm']/1000 + .002 + offset
        land += normal * (release_height-float((land-table)@normal))
        transit_height = max(float((raised-pad*initial[:,2]-table)@normal),
                             release_height+settings['basket_transit_clearance_mm']/1000)
        lifted = grasp.copy()
        lifted[:3,3] += normal*(transit_height-grasp_height)
        lift = lifted
        raised = lift[:3,3]+pad*initial[:,2]
        placement = dict(mode='container', measured_rim_height_mm=settings['basket_rim_height_mm'],
                         rim_upper_height_mm=rim_upper*1000,
                         contents_upper_height_mm=contents,obstacle_guard_height_mm=guard_upper*1000,
                         grasp_ee_height_mm=grasp_height*1000,
                         hand_below_ee_mm=hand_offset*1000, load_below_ee_mm=load_offset*1000,
                         clearance_offset_mm=offset*1000,
                         release_ee_height_mm=release_height*1000,
                         lowest_modeled_height_mm=(release_height-max(hand_offset,load_offset))*1000,
                         transit_ee_height_mm=transit_height*1000,
                         container_geometry=options['container_geometry'],
                         release_clearance_mm=settings['release_clearance_mm'],
                         release_target_reserve_mm=2.,
                         # Tool +Z points downward for all vertical pick candidates.
                         load_check_points_ee=[[0., 0., offset]],
                         rim_plane_point_base_m=(table+normal*guard_upper).tolist(),
                         rim_plane_normal_base=normal.tolist())
    carry = [rigid(initial, raised - pad * initial[:, 2])]
    if options['rotation_deg']:
        carry.append(rigid(final, raised - pad * final[:, 2]))
    carry.extend((rigid(final, raised + delta - pad * final[:, 2]), rigid(final, land)))
    result = dict(approach=approach, descent=grasp, lift=lift, carry=carry,
                  place_lift=rigid(final, land + .15 * normal))
    if placement is not None:
        result['placement'] = placement
    return result
