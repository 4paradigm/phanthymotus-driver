"""Calibrated tabletop pick and drop with base-frame placement coordinates."""
import math
import threading
from uuid import uuid4

from agilex.piper.completion import run_async
from agilex.piper.intent_control import CONTROL, public_error
from agilex.piper.intent_motion import checked_state, end_pose
from agilex.piper.joint_trajectory import execute_trajectory
from agilex.piper.moveit_planner import MoveItPlanner
from agilex.piper.pick_inputs import PickInputs
from agilex.piper.user_motion import Transform, tcp_transform, vector
from common.vendor_runtime import action_schema, tool


NAME = 'pick_and_drop'


def project_xy(matrix, pixel):
    u, v = pixel
    a, b, c, d, e, f, g, h, i = matrix
    scale = g * u + h * v + i
    if abs(scale) < 1e-9:
        raise ValueError('Pixel falls outside the calibrated projection.')
    return ((a * u + b * v + c) / scale, (d * u + e * v + f) / scale)


def rectangle_grasp(project, corners, open_mm, config):
    """Choose a calibrated parallel-jaw grip across the shorter rectangle dimension."""
    if not isinstance(corners, (list, tuple)) or len(corners) != 4:
        raise ValueError('A rectangular top outline is required for automatic grasp orientation.')
    projected = [project(vector(point, 2, 'rectangle corner')) for point in corners]
    edges = [(end[0] - start[0], end[1] - start[1])
             for start, end in zip(projected, projected[1:] + projected[:1])]
    lengths = [math.hypot(*edge) for edge in edges]
    if (any(length <= 0 or not math.isfinite(length) for length in lengths)
            or any(abs(lengths[i] - lengths[i + 2]) > 0.1 * max(lengths[i], lengths[i + 2])
                   for i in range(2))
            or any(abs(sum(a * b for a, b in zip(edges[i], edges[(i + 1) % 4])))
                   > 0.17 * lengths[i] * lengths[(i + 1) % 4] for i in range(4))):
        raise ValueError('Projected outline is not rectangular enough for a reliable grasp.')
    offset, clearance, compression = vector(
        config, 3, 'rectangle_grasp [jaw yaw offset, opening clearance, contact compression]')
    if not 0 < clearance < open_mm or not 0 <= compression < .5:
        raise ValueError('Configure positive opening clearance and contact compression below 0.5 mm.')
    spans = [(lengths[i] + lengths[i + 2]) / 2 for i in range(2)]
    short = min(range(2), key=spans.__getitem__)
    width = spans[short]
    if width + clearance > open_mm:
        raise ValueError('The block is too wide for the configured gripper opening.')
    if width <= compression:
        raise ValueError('The configured contact compression exceeds the block width.')
    dx, dy = edges[short]
    yaw = math.degrees(math.atan2(dy, dx)) + offset
    centre = tuple(sum(axis) / 4 for axis in zip(*projected))
    return centre, width, width - compression, (yaw + 180) % 360 - 180


class PickAndDrop:
    def __init__(self, runtime, scene, arms=None, profile=None):
        self.runtime = runtime
        self.scene = scene
        self.lock = threading.Lock()
        self.preview = None
        self.arms = arms or {}
        self.profile = profile
        self.active_runtime = None
        self.inputs = PickInputs(runtime, profile.sources if profile else None)

    def _runtime_for(self, side):
        return self.arms[side] if self.profile else self.runtime

    def get_tools(self):
        frame = 'world' if self.profile else 'arm base frame'
        schema = action_schema({
            'preview_placement': (['object_id', 'arm', 'x_mm', 'y_mm', 'rotation_deg'], f'Preview pick and drop in {frame} coordinates.'),
            'execute': (['preview_id', 'confirm_motion'], 'Execute the reviewed pick and drop.'),
            'cancel': ([], 'Cancel the current pick and drop.'),
            'info': ([], 'Read configuration and the latest task result.'),
        }, {
            'object_id': {'type': 'string', 'description': 'Object ID from Scene Inspect.'},
            'x_mm': {'type': 'number', 'description': f'Drop centre X in {frame}, mm.'},
            'y_mm': {'type': 'number', 'description': f'Drop centre Y in {frame}, mm.'},
            'arm': {'type': 'string', 'enum': ['left', 'right'],
                    'description': 'Select the left or right calibrated PiPER arm.'},
            'rotation_deg': {'type': 'number', 'minimum': -180, 'maximum': 180, 'default': 0,
                             'description': 'Placement rotation relative to grasp, clockwise from above.'},
            'preview_id': {'type': 'string'},
            'confirm_motion': {'type': 'boolean', 'const': True},
        })
        schema.update({'x-resource': 'arm', 'x-is-dangerous': True,
                       'x-hooks': {'on_interrupt_motion': {'action': 'cancel'}},
                       'x-completion': {'actions': ['execute'], 'timeout': 900}})
        return [tool(NAME, 'actuator', f'Pick a detected block and place it at an XY target in {frame} coordinates.',
                     schema, topic_in=[{'format': fmt, 'desc': channel}
                                       for channel, fmt in zip(self.inputs.channels, self.inputs.formats)])]

    def start(self):
        for runtime in self.arms.values() if self.profile else (self.runtime,):
            with runtime.lifecycle:
                runtime.stopped_cards.discard(NAME)
        return {'state': 'ready'}

    def stop(self):
        result = self._stop_card()
        for runtime in self.arms.values():
            if runtime is not self.runtime:
                runtime.stop()
        return result

    def _stop_card(self):
        with self.lock:
            self.preview = None
            result = (self.active_runtime or self.runtime).request_stop(NAME)
            self.inputs.close()
            return result

    def _plan(self, args):
        config = self.runtime.config.get(NAME)
        if not config:
            raise RuntimeError('Configure a calibrated Pick and Drop workspace first.')
        side = args.get('arm', config.get('arm'))
        if side not in {'left', 'right'}:
            raise ValueError('Select Left or Right for Pick and Drop.')
        runtime = self._runtime_for(side)
        tcp_transform(runtime.config)
        if not self.profile and config.get('can_interface') != runtime.config.get('can_interface', 'can0'):
            raise ValueError('Pick and Drop calibration does not match the active CAN interface.')
        if not self.profile and side != config.get('arm'):
            raise ValueError(f"Pick and Drop is configured for the {config.get('arm')} arm.")
        rotation, = vector([args.get('rotation_deg', 0)], 1, 'rotation_deg')
        if not -180 <= rotation <= 180:
            raise ValueError('rotation_deg must be between -180 and 180 degrees.')
        mapped = self.runtime.config.get('eef_feedback_can_interfaces')
        if not self.profile and mapped and mapped.get(side) != config['can_interface']:
            raise ValueError('Pick and Drop arm does not match the configured CAN mapping.')

        target = self.scene.resolve_object(args.get('object_id'), max_age=30)
        camera_topic = self.profile.sources['front'] if self.profile else config.get('camera_topic')
        image_size = self.profile.size if self.profile else config.get('image_size_px')
        if target['input_topic'] != camera_topic or target['image_size_px'] != image_size:
            raise ValueError('Observation camera or image resolution does not match calibration.')
        block_center = target['object']['center_px']
        if self.profile:
            observation = self.inputs.verify(target, include_depth=True)
            locate = self.profile.align_observation_depth(
                observation['depth_payload'], config.get('front_rgbd_calibration'))
            pick_x, pick_y, surface_z = locate(block_center)
            pick = (pick_x, pick_y)
            nominal_z, = vector([config.get('block_top_world_z_mm')], 1, 'block_top_world_z_mm')
            height_delta = surface_z - nominal_z
            tolerance, = vector([config.get('block_top_tolerance_mm', 10)], 1, 'block_top_tolerance_mm')
            if tolerance <= 0 or abs(height_delta) > tolerance:
                raise ValueError('Measured block top is outside the commissioned height range.')

            def project(pixel):
                return self.profile.project(pixel, surface_z)

            def nearby_xy(pixel):
                return locate(pixel)[:2]
        else:
            self.inputs.verify(target)
            matrix = vector(config.get('image_to_block_top_xy_mm'), 9, 'image_to_block_top_xy_mm')

            def project(pixel):
                return project_xy(matrix, pixel)

            pick = project(block_center)
            nearby_xy = project
            height_delta = 0.
        xmin, xmax, ymin, ymax = vector(config.get('workspace_xy_mm'), 4, 'workspace_xy_mm')
        grasp_z, release_z, travel_z = vector(config.get('heights_mm'), 3, 'heights_mm')
        if travel_z <= max(grasp_z, release_z) or release_z < grasp_z:
            raise ValueError('Configure valid grasp, release and travel heights.')
        rpy = vector(config.get('tool_rpy_deg'), 3, 'tool_rpy_deg')
        open_mm, grasp_mm, min_effort, spacing = vector(config.get('block_grasp'),
                                                        4, 'block_grasp')
        if not 0 <= grasp_mm < open_mm or min_effort <= 0 or spacing <= 0:
            raise ValueError('Configure valid gripper openings, grip effort and block clearance.')
        grasp_span = None
        if config.get('rectangle_grasp') is not None:
            pick, grasp_span, grasp_mm, yaw = rectangle_grasp(
                project, target['object'].get('rectangle_px'), open_mm, config['rectangle_grasp'])
            # Parallel jaws have equivalent orientations 180 degrees apart.
            yaw = rpy[2] + (yaw - rpy[2] + 90) % 180 - 90
            rpy = (*rpy[:2], (yaw + 180) % 360 - 180)
        drop = vector([args.get('x_mm'), args.get('y_mm')], 2, 'drop XY')
        for x, y in (pick, drop):
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                raise ValueError('Pick or drop is outside the calibrated tabletop workspace.')
        if math.dist(pick, drop) < spacing:
            raise ValueError('Pick and drop positions are too close.')
        for item in target['objects']:
            if item['object_id'] != target['object']['object_id']:
                xy = nearby_xy(item['center_px'])
                if min(math.dist(xy, pick), math.dist(xy, drop)) < spacing:
                    raise ValueError('Another detected block is too close to the pick or drop position.')

        actual_grasp_z = grasp_z + height_delta
        if actual_grasp_z >= travel_z:
            raise ValueError('Measured grasp height must be below travel height.')
        pick_above = (*pick, travel_z, *rpy)
        drop_rpy = (*rpy[:2], (rpy[2] - rotation + 180) % 360 - 180)
        drop_above = (*drop, travel_z, *drop_rpy)
        frame = 'world' if self.profile else 'base_link'
        plan = {'arm': side, 'frame_id': frame, 'object_id': target['object']['object_id'],
                'color': target['object']['color'], 'pick_xy_mm': pick, 'drop_xy_mm': drop,
                'pick_tcp_pose_mm_deg': (*pick, actual_grasp_z, *rpy),
                'drop_tcp_pose_mm_deg': (*drop, release_z, *drop_rpy), 'rotation_deg': rotation,
                'pick_above': pick_above, 'drop_above': drop_above, 'workspace': (xmin, xmax, ymin, ymax),
                'grasp_span_mm': grasp_span, 'tool_yaw_deg': rpy[2],
                'path_mode': 'moveit', 'planning_phase': 'on_execute', 'open_mm': open_mm, 'grasp_mm': grasp_mm,
                'min_effort_nm': min_effort}
        if self.profile:
            plan['measured_block_top_z_mm'] = surface_z
            base_from_world = self.profile.world_from_base[side].inverse()
            plan['base_tcp_poses_mm_deg'] = {
                key: base_from_world.compose(Transform.from_pose(plan[key])).values()
                for key in ('pick_tcp_pose_mm_deg', 'drop_tcp_pose_mm_deg', 'pick_above', 'drop_above')
            }
        return plan

    def _verify_grasp(self, plan):
        grip = self._runtime_for(plan['arm']).connected().get_gripper()
        if (not grip.enabled or grip.error_code or abs(grip.width_mm - plan['grasp_mm']) > .5
                or abs(grip.effort_nm) < plan['min_effort_nm']):
            raise RuntimeError('Gripper feedback did not confirm a grasp.')

    def _execute(self, action, args):
        plan = args['plan']
        runtime = self._runtime_for(plan['arm'])
        runtime.require_motion_permission()
        position = end_pose(runtime.connected(cancel_event=runtime.cancel))
        tip = Transform.from_pose((*position.position_mm, *position.orientation_deg)).compose(
            tcp_transform(runtime.config))
        if self.profile:
            tip = self.profile.world_from_base[plan['arm']].compose(tip)
        x, y, z, *_ = tip.values()
        xmin, xmax, ymin, ymax = plan['workspace']
        if not (xmin <= x <= xmax and ymin <= y <= ymax and z >= plan['pick_above'][2] - 1):
            raise RuntimeError('Start above the calibrated workspace at travel height or higher.')
        config = runtime.config[NAME].get('moveit')
        poses = plan.get('base_tcp_poses_mm_deg', plan)
        if (not isinstance(config, dict) or config.get('planning_frame') != 'base_link'
                or not all(isinstance(config.get(key), str) and config[key] for key in ('group', 'tool_link'))
                or not isinstance(config.get('touch_links'), list) or not config['touch_links']
                or not all(isinstance(link, str) and link for link in config['touch_links'])):
            raise ValueError('Configure the MoveIt group, base_link frame, tool link and touch links.')
        size = vector(config.get('payload_size_mm'), 3, 'payload_size_mm')
        if min(size) <= 0 or (plan['grasp_span_mm'] is not None and
                              min(size[:2]) + .5 < plan['grasp_span_mm']):
            raise ValueError('Configured payload box does not cover the observed block.')
        payload = {'size_mm': size, 'pose_mm_deg': vector(
            config.get('payload_pose_mm_deg'), 6, 'payload_pose_mm_deg')}
        inverse_tcp = tcp_transform(runtime.config).inverse()
        driver = runtime.connected()

        def check():
            if runtime.cancel.is_set():
                raise RuntimeError('Pick and Drop cancelled.')
            runtime.require_motion_permission()

        planner = MoveItPlanner(runtime, config, check)
        open_args = runtime._args(CONTROL, 'set_gripper_opening', {'width_mm': plan['open_mm']})
        grasp_args = runtime._args(CONTROL, 'set_gripper_opening', {'width_mm': plan['grasp_mm']})

        def plan_phase(waypoints, attached=None):
            planner.check_scene()
            start = self.inputs.measured_joints(plan['arm']) if self.profile else self.inputs.measured_joints()
            measured = checked_state(driver, ready=True).joints_deg
            if max(abs(a - b) for a, b in zip(start, measured)) > .5:
                raise RuntimeError('Canvas joints and the Driver measured position disagree.')
            bounds = driver.joint_bounds_deg()
            segments = []
            for stage, tcp, straight in waypoints:
                check()
                link_pose = Transform.from_pose(tcp).compose(inverse_tcp).values()
                trajectory = planner.plan(start, link_pose, straight=straight, payload=attached)
                if any(not lo <= value <= hi for _, point in trajectory
                       for value, (lo, hi) in zip(point, bounds)):
                    raise ValueError(f'{stage}: planned trajectory exceeds effective joint limits.')
                segments.append((stage, trajectory))
                start = trajectory[-1][1]
            return segments

        def execute_segments(segments, *, verify_lift=False):
            for stage, trajectory in segments:
                try:
                    execute_trajectory(runtime, trajectory)
                    if verify_lift and stage == 'lift':
                        self._verify_grasp(plan)
                except (RuntimeError, ValueError, OSError) as exc:
                    raise RuntimeError(f'{stage}: {public_error(exc)}') from exc

        runtime.worker_context.public_call = (NAME, action)
        try:
            try:
                approach = plan_phase((
                    ('approach_pick', poses['pick_above'], False),
                    ('descend_pick', poses['pick_tcp_pose_mm_deg'], True),
                ))
            except (RuntimeError, ValueError, OSError) as exc:
                raise RuntimeError(f'plan_pick: {public_error(exc)}') from exc
            self.scene.resolve_object(plan['object_id'], max_age=30)
            runtime.dispatch_sync('set_gripper_opening', open_args)
            execute_segments(approach)
            try:
                runtime.dispatch_sync('set_gripper_opening', grasp_args)
                self._verify_grasp(plan)
            except (RuntimeError, ValueError, OSError) as exc:
                raise RuntimeError(f'grasp: {public_error(exc)}') from exc

            try:
                transfer = plan_phase((
                    ('lift', poses['pick_above'], True),
                    ('approach_drop', poses['drop_above'], False),
                    ('descend_drop', poses['drop_tcp_pose_mm_deg'], True),
                    ('retreat', poses['drop_above'], True),
                ), attached=payload)
            except (RuntimeError, ValueError, OSError) as exc:
                raise RuntimeError(f'plan_place: object may be held; {public_error(exc)}') from exc
            self._verify_grasp(plan)
            execute_segments(transfer[:-1], verify_lift=True)
            try:
                runtime.dispatch_sync('set_gripper_opening', open_args)
            except (RuntimeError, ValueError, OSError) as exc:
                raise RuntimeError(f'release: {public_error(exc)}') from exc
            execute_segments(transfer[-1:])
        finally:
            runtime.worker_context.public_call = None
        return {'state': 'completed', 'object_id': plan['object_id'], 'arm': plan['arm'],
                'drop_xy_mm': plan['drop_xy_mm'], 'frame_id': plan['frame_id'], 'rotation_deg': plan['rotation_deg'],
                'grasp_verified': True, 'release_completed': True}

    def dispatch(self, action, args):
        if action == 'start':
            with self.lock:
                self.inputs.bind(args)
                return self.start()
        if action == 'stop':
            return self._stop_card()
        if action == 'cancel':
            with self.lock:
                self.preview = None
                result = (self.active_runtime or self.runtime).request_stop(NAME)
                self.start()
                return result
        if action == 'info':
            return {'configured': bool(self.runtime.config.get(NAME)),
                    'last_action': (self.active_runtime or self.runtime).last_actions.get(NAME),
                    'input_topics': list(self.inputs.topics),
                    'topic_in': self.get_tools()[0]['topic_in']}
        with self.lock:
            if action == 'preview_placement':
                self.preview = None
                plan = self._plan(args)
                identity = uuid4().hex
                self.preview = (identity, plan)
                return {'state': 'preview', 'preview_id': identity, **plan}
            if action != 'execute':
                raise ValueError('Unsupported Pick and Drop action.')
            if args.get('confirm_motion') is not True:
                raise ValueError('Confirm the preview before executing.')
            if self.preview is None or args.get('preview_id') != self.preview[0]:
                raise ValueError('An active Pick and Drop preview is required.')
            _, plan = self.preview
            self.preview = None
            x, y = plan['drop_xy_mm']
            if plan != self._plan({'object_id': plan['object_id'], 'x_mm': x, 'y_mm': y,
                                   'arm': plan['arm'], 'rotation_deg': plan['rotation_deg']}):
                raise ValueError('The calibrated preview changed. Preview again.')
            if self.active_runtime and self.active_runtime.gate.locked():
                raise RuntimeError('Another Pick and Drop operation is still running.')
            runtime = self._runtime_for(plan['arm'])
            runtime.require_motion_permission()
            self.active_runtime = runtime
            return run_async(runtime, NAME, action, {'plan': plan},
                             error_text=public_error, execute=self._execute)
