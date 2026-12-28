"""A small simulation of the carton pick: a box on the floor, a camera, and the robot's kinematics.

Runs the real card, the real planner and the real URDF kinematics against a
simulated world, so the whole decision chain can be checked without hardware:

    python3 sim_carton_pick.py            # table of runs
    python3 sim_carton_pick.py --svg out  # also draws each run (top view)

The world is simple on purpose. The camera turns the box into an image frame
the way vop would (a box closer to the robot looks larger and lower), the base
moves by odometry, the lift follows its target, and the arms follow the joint
commands. Grasping succeeds only when the wrists really end up on the two sides
of the box at the right height, which is judged with forward kinematics.
"""
import json
import math
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import carton_pick
from arm_control import parse_arm_urdf
from carton_camera import PICTURE_HEIGHT, PAD_TOP, Camera
from carton_gripper import axes_in_world, hold_point, in_wrist, tray_level
from carton_kinematics import ARM_JOINT_FIELDS, ArmModel, mirror_signs, symmetric_deg_to_left_raw, symmetric_deg_to_right_raw
from carton_pick import ARMS_UP_DEG, CartonPickPlugin

URDF = (HERE.parent / 'resource' / 'cruzr_y1.urdf').read_text(encoding='utf-8')
LEFT = ArmModel(URDF, 'left')
RIGHT = ArmModel(URDF, 'right')
MODELS = {'left': LEFT, 'right': RIGHT}

ROBOT = {
    'measured': True, 'grasp_distance_cm': 35, 'align_distance_cm': 55, 'forward_scale': 0.9, 'sideways_scale': 0.8,
    'align_tolerance_cm': 4, 'hold_below_top_cm': 0, 'clamp_behind_front_m': 0.07, 'clamp_axial_m': 0.154,
    'shoulder_height_m': 0.875, 'front_offset_m': 0.275, 'max_spread_m': 0.55, 'lift_range_m': [-0.35, 0.4],
    'min_move_m': 0.01,
}

# How each clamp sits on its wrist, as the card works it out from the ready pose.
SIGNS = mirror_signs(URDF)
READY_RAW = {'left': symmetric_deg_to_left_raw(ARMS_UP_DEG), 'right': symmetric_deg_to_right_raw(ARMS_UP_DEG, SIGNS)}
CLAMP_FIXED = {side: in_wrist(model, READY_RAW[side]) for side, model in MODELS.items()}

# The head camera as it was measured on the robot on 2026-12-23: the same
# values the card is configured with.
CAMERA_POSE = {'height_m': 1.581, 'pitch_down_deg': 40.8, 'yaw_deg': 0.4, 'front_offset_m': 0.19}


class World:
    """Where things are: the box on the floor and the robot's base.

    `box_x` is measured from the robot's base to the near face of the box;
    `box_y` is the sideways offset of the box's centre, positive to the left.
    `width` is across the box, from the robot's point of view, and `depth`
    from its near face to its far face; a box is as deep as it is wide unless
    told otherwise.
    """

    FRONT_OFFSET_M = 0.275   # half of the robot's 550 mm length

    def __init__(self, box_x, box_y, width, height, depth=None):
        self.box = {'x': box_x, 'y': box_y, 'width': width, 'height': height, 'depth': width if depth is None else depth}
        self.base = [0.0, 0.0]
        self.camera = Camera(**CAMERA_POSE)
        self.lift = 0.0
        self.joints = {'left': [0.0] * 7, 'right': [0.0] * 7}
        self.held = False

    def near_face(self):
        """Distance from the robot's front edge to the near face of the box, in metres."""
        return self.box['x'] - self.base[0] - self.FRONT_OFFSET_M

    def frame(self):
        """The box as the camera sees it, from where it stands in front of the robot.

        The eight corners of the box go through the real camera model and are
        enclosed in one rectangle, which is what a detector hands out. A
        corner outside the picture is not seen, as with a real camera: close
        in, the bottom of the picture cuts the box off. The camera is fixed
        to the robot, so it moves with the base; a box that is held rises
        with the torso.

        The camera here is an ideal one: the rectangle ends exactly where the
        box meets the floor. On the robot the detector's rectangle runs a few
        rows below that, which is what the card's distance correction makes
        up for, and which this simulation knows nothing of.
        """
        box, base = self.box, self.base
        rise = 0.22 if self.held else 0.0
        corners = []
        for x in (box['x'], box['x'] + box['depth']):
            for y in (box['y'] - box['width'] / 2, box['y'] + box['width'] / 2):
                for z in (0.0, box['height']):
                    # The camera sits behind the robot's front edge, so the
                    # box is that much further from it than from the edge.
                    pixel = self.camera.project(x - base[0] - self.FRONT_OFFSET_M + self.camera.front_offset,
                                                y - base[1], z + rise - self.camera.height)
                    if pixel is not None and 0 <= pixel[1] - PAD_TOP <= PICTURE_HEIGHT - 1:
                        corners.append(pixel)
        if not corners:
            return {'timestamp': time.time(), 'objects': []}
        # The time on the robot, as the real detector stamps its frames.
        return {'timestamp': time.time(), 'objects': [{'name': 'cardboard box', 'confidence': 0.95,
                                                       'bbox': [min(p[0] for p in corners), min(p[1] for p in corners),
                                                                max(p[0] for p in corners), max(p[1] for p in corners)]}]}


class SimVision:
    """What the detector gives, as the card's own Vision keeps it: a few seconds of frames.

    `misses` makes the detector leave the box out of that share of its frames,
    as it does on the robot when the light is poor. The frames are still
    published, only without the box in them.
    """

    def __init__(self, world, misses=0.0):
        self.world = world
        self.misses = misses
        self.frames = []
        self.count = 0

    def _publish(self):
        frame = self.world.frame()
        self.count += 1
        if self.misses and (self.count % 100) < self.misses * 100:
            frame = {**frame, 'objects': []}
        # The detector on the robot gives about four frames a second. The
        # simulation runs far faster than that, so time is moved on to its
        # pace: otherwise the card would have a frame or two to look back
        # through, where on the robot it has a dozen.
        stamp = time.time() + self.count * 0.25
        frame['timestamp'] = stamp
        self.frames.append(frame)
        self.frames = [kept for kept in self.frames if stamp - kept['timestamp'] <= 3.0]
        return frame

    def latest(self, after=None, timeout_s=5.0):
        for _ in range(16):
            frame = self._publish()
            if after is None or frame['timestamp'] > after:
                return frame
        return None

    def recent(self, after=None, within_s=0.0):
        frames = [frame for frame in self.frames if after is None or frame['timestamp'] > after]
        if not frames:
            return []
        return [frame for frame in frames if frames[-1]['timestamp'] - frame['timestamp'] <= within_s]


class SimBase:
    def __init__(self, world):
        self.world = world
        self.moves = []
        self.notify = None
        self.stopped = 0
        self.hold_s = 0.0      # how long a move takes before it reports
        self.on_move = None    # called when a move starts, for tests

    def dispatch(self, action, args):
        if action != 'move_relative':
            if action == 'stop_move':
                self.stopped += 1
            return {'state': 'idle'}
        self.moves.append((args['x'], args['y']))
        ident = 'move-%d' % len(self.moves)
        threading.Thread(target=self._finish, args=(ident, args), daemon=True).start()
        if self.on_move:
            self.on_move()
        return {'state': 'moving', 'action_id': ident}

    def _finish(self, ident, args):
        time.sleep(self.hold_s)
        self.world.base[0] += args['x'] * ROBOT['forward_scale']
        self.world.base[1] += args['y'] * ROBOT['sideways_scale']
        self.notify(ident, 'completed', {}, 'base_drive')


class SimArm:
    """The arms as the joint control card drives them, in symmetric degrees.

    They start stretched out straight ahead, every joint at zero, unless
    `hanging` is set: then they hang at the robot's sides, as they do after
    the robot is switched on, by the joint angles it reports then.
    """

    HANGING = (-75.6, -7.5, 0.0, 0.0, 0.0, 0.0, 0.0)

    def __init__(self, world, hanging=False):
        self.world = world
        self.collision_model = parse_arm_urdf(URDF)[2]
        start = self.HANGING if hanging else (0.0,) * len(ARM_JOINT_FIELDS)
        self.current = {side: dict(zip(ARM_JOINT_FIELDS, start)) for side in ('left', 'right')}
        self.moves = 0
        self.cancelled = 0
        self.on_move = None    # called after a move is applied, for tests
        self.latest = None     # the outcome of the last move, as the real card keeps it
        self._apply()

    def dispatch(self, action, args):
        if action == 'start':
            # Starting the card again forgets the outcome of the last move,
            # as it does on the robot; from then the card is idle.
            self.latest = None
            return {'state': 'ready'}
        if action == 'info':
            current = {}
            for side, prefix in (('left', 'l'), ('right', 'r')):
                current.update({prefix + '_' + f: v for f, v in self.current[side].items()})
            return {'state': 'ready', 'current_deg': current}
        if action == 'move_separate':
            left, right = ([args.get(prefix + f, self.current[side][f]) for f in ARM_JOINT_FIELDS]
                           for side, prefix in (('left', 'l_'), ('right', 'r_')))
            goal = {'left': symmetric_deg_to_left_raw(left), 'right': symmetric_deg_to_right_raw(right, SIGNS)}
            try:
                self.collision_model.check_path(self.world.joints, goal, self.world.lift)
            except ValueError as exc:
                return {'state': 'error', 'error': str(exc)}
            self.moves += 1
            for side, prefix in (('left', 'l_'), ('right', 'r_')):
                for field in ARM_JOINT_FIELDS:
                    if args.get(prefix + field) is not None:
                        self.current[side][field] = args[prefix + field]
            self._apply()
            ident = 'arm-%d' % self.moves
            self.latest = {'state': 'succeeded', 'action_id': ident}
            if self.on_move:
                self.on_move()
            return {'state': 'running', 'action_id': ident}
        if action == 'action_status':
            # As the real arm card tells it. A move in the simulation is made
            # at once, so what is left is what the real card answers after a
            # move has ended: the outcome of that move, until the card is
            # started again, from when it is idle, with no action.
            if self.latest is not None:
                return self.latest
            return {'state': 'idle', 'action_id': None, 'active': None}
        if action == 'cancel':
            self.cancelled += 1
            self.latest = {'state': 'stopped'}
            return {'state': 'idle', 'action_id': None, 'active': None}
        if action == 'home':
            # The factory home pose, which has the arms hanging close to the body.
            tucked = LEFT.inverse((0.30, 0.22, 0.55), 0.0)
            for side, prefix in (('left', 'l_'), ('right', 'r_')):
                for index, field in enumerate(ARM_JOINT_FIELDS):
                    self.current[side][field] = round(math.degrees(tucked[index]), 2)
            self.moves += 1
            self._apply()
            return {'state': 'running', 'action_id': 'arm-home'}
        return {'state': 'idle'}

    def _apply(self):
        """Each arm's symmetric degrees back to its own raw joint values."""
        from carton_kinematics import mirror_signs
        signs = mirror_signs(URDF)
        for index, field in enumerate(ARM_JOINT_FIELDS):
            # As the arm_control card reads them: the left arm in raw degrees,
            # the right arm with each angle multiplied by its mirror sign.
            self.world.joints['left'][index] = math.radians(self.current['left'][field])
            self.world.joints['right'][index] = math.radians(self.current['right'][field]) * signs[index]


class SimLift:
    def __init__(self, world):
        self.world = world
        self.calls = []

    def dispatch(self, action, args):
        if action == 'info':
            # As the real lift card tells it: a record about the joint until
            # the torso has moved, and one number after that.
            if self.calls:
                position = self.world.lift
            else:
                position = {'joint_id': 'prismatic_joint', 'native_joint_id': 'joint-torso-lift', 'units': 'm',
                            'position': self.world.lift, 'within_limits': True}
            return {'state': 'idle', 'position': position}
        if action == 'set_position':
            self.calls.append(args['position_m'])
            # A box only comes up with the clamp if the hooks are really on its
            # two sides at the moment the lift starts to rise.
            if args['position_m'] > self.world.lift:
                self.world.held = grasp_is_real(self.world)
            self.world.lift = args['position_m']
            return {'state': 'moving', 'action_id': 'lift'}
        if action == 'action_status':
            return {'state': 'idle', 'latest': {'status': 'completed'}}
        return {'state': 'idle'}


class SimWorker:
    def __init__(self):
        self.estop = False
        self.unreadable = False

    def call(self, method, **params):
        if method == 'estop.latest':
            if self.unreadable:
                return {'estop': None, 'sources': {}}
            system = {'available': True, 'estop': self.estop, 'fault': False}
            return {'estop': None, 'sources': {'system': system}}


def clamps_now(world):
    """Where each clamp holds and how it is turned, from forward kinematics of the arms as they stand."""
    return [(hold_point(model, world.joints[side], world.lift, CLAMP_FIXED[side], ROBOT['clamp_axial_m']),
             axes_in_world(model, world.joints[side], world.lift, CLAMP_FIXED[side])) for side, model in MODELS.items()]


def grasp_is_real(world):
    """Forward kinematics decides whether the clamps really hold the box at the top edges of its two side walls, trays up."""
    centre_y = world.box['y'] - world.base[1]
    x = ROBOT['front_offset_m'] + ROBOT['grasp_distance_cm'] / 100.0 + ROBOT['clamp_behind_front_m']
    wanted = [(x, centre_y + world.box['width'] / 2, world.box['height']),
              (x, centre_y - world.box['width'] / 2, world.box['height'])]
    for (held, axes), target in zip(clamps_now(world), wanted):
        if any(abs(a - b) > 0.03 for a, b in zip(held, target)) or not tray_level(axes):
            return False
    return True


def run(box_x, box_y, width=0.51, height=0.22):
    carton_pick.ARM_JOINT_FIELDS = ARM_JOINT_FIELDS
    world = World(box_x, box_y, width, height)
    base, arm, lift = SimBase(world), SimArm(world, hanging=True), SimLift(world)
    world.lift = 0.38
    config = {'robot': ROBOT, 'camera': CAMERA_POSE, 'camera_trusted': True, 'retry_distances_cm': [30, 40]}
    plugin = CartonPickPlugin(config, SimWorker(), None, URDF, 'cruzr', None,
                              parts={'vision': SimVision(world), 'base': base, 'arm': arm, 'lift': lift})
    base.notify = plugin._base_notified
    trace = []
    real_move = plugin._move_joints
    def traced(left, right, targets=None):
        trace.append(('wrist', LEFT.position(left, world.lift), RIGHT.position(right, world.lift)))
        trace.append(('clamp', [(hold_point(model, q, world.lift, CLAMP_FIXED[side], ROBOT['clamp_axial_m']))
                                for side, model, q in (('left', LEFT, left), ('right', RIGHT, right))]))
        return real_move(left, right, targets)
    plugin._move_joints = traced
    real_dispatch = base.dispatch
    def traced_base(action, args):
        if action == 'move_relative':
            trace.append(('base', list(world.base), [args['x'], args['y']]))
        return real_dispatch(action, args)
    base.dispatch = traced_base
    plugin.dispatch('pick', {'confirm_motion': True})
    plugin.thread.join(timeout=10)
    result = plugin.latest
    held = world.held
    if held:
        trace.append(('wrist', LEFT.position(world.joints['left'], world.lift), RIGHT.position(world.joints['right'], world.lift)))
    trace.append(('final', list(world.base)))
    return {'status': result['status'] if result else 'timeout', 'error': (result or {}).get('result', {}).get('error'),
            'moves': len(base.moves), 'base_y': round(world.base[1], 3), 'base_x': round(world.base[0], 3),
            'held_for_real': held, 'retried': (result or {}).get('result', {}).get('retried', False),
            'lift': [round(v, 3) for v in lift.calls], 'trace': trace, 'box': dict(world.box),
            'joints': {side: list(values) for side, values in world.joints.items()}, 'final_lift': world.lift}


def _scene(row, case):
    """One run drawn from above and from the side, in metres."""
    box, trace = row['box'], row['trace']
    scale, margin = 260.0, 20   # pixels per metre
    xs = [0.0, box['x'] + box['depth'] / 2] + [p[0] for kind, *rest in trace if kind == 'base' for p in rest[:1]]
    width_px = int(margin * 2 + 1.6 * scale)
    height_px = int(margin * 2 + 1.3 * scale)
    def top(x, y):
        return margin + (0.9 - y) * scale, margin + (1.45 - x) * scale
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (width_px, height_px, width_px, height_px),
             '<rect width="100%" height="100%" fill="#fbfaf7"/>']
    for step in (0.25, 0.5, 0.75, 1.0, 1.25):
        px, _ = top(step, 0)
        parts.append('<line x1="%d" y1="%.0f" x2="%d" y2="%.0f" stroke="#e6e2da"/>' % (margin, px, width_px - margin, px))
        parts.append('<text x="%d" y="%.0f" font-size="11" fill="#9a948a">%d cm</text>' % (margin + 2, px - 3, step * 100))
    # the robot: 0.55 m long, 0.65 m wide, drawn where it started and where it ended
    for base, dash in (([0.0, 0.0], '4 3'), ([trace[-1][1][0], trace[-1][1][1]], '')):
        x0, y0 = top(base[0] - 0.275, base[1] + 0.325)
        x1, y1 = top(base[0] + 0.275, base[1] - 0.325)
        parts.append('<rect x="%.0f" y="%.0f" width="%.0f" height="%.0f" rx="6" fill="%s" stroke="#3b3a36" stroke-dasharray="%s"/>' % (
            x0, y0, x1 - x0, y1 - y0, '#dfe6f5' if dash else '#b9c9ea', dash))
    # the path the base took
    points = ' '.join('%.0f,%.0f' % top(p[0], p[1]) for kind, *rest in trace if kind == 'base' for p in rest[:1])
    if points:
        parts.append('<polyline points="%s" fill="none" stroke="#c9822b" stroke-width="2"/>' % points)
    # the box on the floor
    bx0, by0 = top(box['x'], box['y'] + box['width'] / 2)
    bx1, by1 = top(box['x'] + box['depth'], box['y'] - box['width'] / 2)
    # The box lies ahead of the robot, which is up the page, so its nearer corner is the lower one on the page.
    parts.append('<rect x="%.0f" y="%.0f" width="%.0f" height="%.0f" fill="#f0dcb5" stroke="#a97c2b"/>'
                 % (min(bx0, bx1), min(by0, by1), abs(bx1 - bx0), abs(by1 - by0)))
    # both arms, at the grasp (or at the last target reached)
    wrists = [rest for kind, *rest in trace if kind == 'wrist']
    if wrists:
        # The arms are told in metres from the robot's base; the page shows the
        # room, so where the base ended is added, as it is to the robot below.
        left, right = wrists[-1]
        base = trace[-1][1]
        for shoulder, wrist in ((L_LEFT_SHOULDER, left), (L_RIGHT_SHOULDER, right)):
            sx, sy = top(shoulder[0] + base[0], shoulder[1] + base[1])
            wx, wy = top(wrist[0] + base[0], wrist[1] + base[1])
            parts.append('<line x1="%.0f" y1="%.0f" x2="%.0f" y2="%.0f" stroke="#2b6cb0" stroke-width="4" stroke-linecap="round"/>' % (sx, sy, wx, wy))
            parts.append('<circle cx="%.0f" cy="%.0f" r="5" fill="%s"/>' % (wx, wy, '#2f9e44' if row['held_for_real'] else '#c92a2a'))
    # where the clamps hold, at the grasp (or at the last target reached)
    clamps = [rest for kind, *rest in trace if kind == 'clamp']
    if clamps:
        for held in clamps[-1][0]:
            hx, hy = top(held[0] + trace[-1][1][0], held[1] + trace[-1][1][1])
            parts.append('<rect x="%.0f" y="%.0f" width="9" height="9" fill="none" stroke="#1f4e8c" stroke-width="2"/>' % (hx - 4, hy - 4))
    label = 'held' if row['held_for_real'] else (row['error'] or row['status'])
    parts.append('<text x="%d" y="%d" font-size="13" fill="#3b3a36">box %s, %d cm wide, %d cm high - %s%s</text>' % (
        margin, 14, '(%d cm ahead, %d cm %s)' % (round((case[0] - World.FRONT_OFFSET_M) * 100), abs(case[1]) * 100,
                                                 'left' if case[1] >= 0 else 'right'), box['width'] * 100, box['height'] * 100, label,
        ' (after a retry)' if row['retried'] else ''))
    parts.append('</svg>')
    return ''.join(parts)


L_LEFT_SHOULDER = (0.0, 0.086)
L_RIGHT_SHOULDER = (0.0, -0.086)


def main():
    near = World.FRONT_OFFSET_M
    cases = [(near + 0.80, 0.0), (near + 0.80, 0.15), (near + 0.80, -0.20), (near + 0.60, 0.05), (near + 1.10, 0.30),
             (near + 0.80, 0.0, 0.40), (near + 0.80, 0.0, 0.60), (near + 0.40, 0.0)]
    rows = [run(*case) for case in cases]
    print('%-14s %-10s %-22s %-5s %-6s %-7s %s' % ('box (x, y)', 'result', 'error', 'moves', 'base x', 'base y', 'really held'))
    for case, row in zip(cases, rows):
        print('%-14s %-10s %-22s %-5d %-6.2f %-7.2f %s' % (str(case[:2]), row['status'], row['error'] or '-', row['moves'],
                                                       row['base_x'], row['base_y'], row['held_for_real']))
    print('held:', sum(1 for r in rows if r['held_for_real']), 'of', len(rows))
    if '--html' in sys.argv:
        path = Path(sys.argv[sys.argv.index('--html') + 1])
        panels = ''.join('<div class="panel">%s</div>' % _scene(row, case) for case, row in zip(cases, rows))
        path.write_text('<!doctype html><meta charset="utf-8"><title>Cruzr Y1 carton pick simulation</title>'
                        '<style>body{font-family:-apple-system,sans-serif;background:#f4f1ea;margin:16px}'
                        'h1{font-size:18px}p{max-width:70em;color:#4a463e}.panel{display:inline-block;margin:8px;'
                        'background:#fff;border:1px solid #e3ded3;border-radius:8px;padding:6px;vertical-align:top}</style>'
                        '<h1>Cruzr Y1 sees a box and decides how to grasp it</h1>'
                        '<p>Each picture is one run of the real card code against the simulated robot, seen from above '
                        '(the robot faces up the page). Blue is the robot, sand is the box, the orange line is where the '
                        'base drove, the thick lines are the two arms, the dots are the wrists and the small squares are '
                        'where the clamps hold. A green dot means the clamps really ended up at the top edges of the '
                        'box\'s two side walls, trays up; red means they did not. %d of %d runs held '
                        'the box.</p>%s' % (sum(1 for r in rows if r['held_for_real']), len(rows), panels), encoding='utf-8')
        print('written', path)


if __name__ == '__main__':
    main()
