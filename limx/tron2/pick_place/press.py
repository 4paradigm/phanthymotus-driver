"""One controlled, closed-jaw press or tap per synchronized wrist observation."""
from . import COMMON_CONFIG, PickPlacePlugin
from .geometry import plan_press, validate_press_args
from .inputs import TOPIC_IN_RGBD

NAME = 'press'


class PressPlugin(PickPlacePlugin):
    name = NAME
    motions = ('observe', 'press')
    optional = ['observation_id', 'press_depth_mm', 'hold_s', 'approach_m']
    params = {'observe': ['confirm_motion'], 'cancel': [], 'recover': ['confirm_recovery'],
              'press': ['point_x', 'point_y', *optional, 'confirm_motion']}
    topics = TOPIC_IN_RGBD
    require_objects = False
    config_fields = {
        **COMMON_CONFIG,
        'press_offset_m': dict(title='Press offset (m)', description='Signed Z offset from target surface to TCP.'),
        'press_close_mm': dict(title='Press gap (mm)', description='Empty jaw gap, at least 3 mm below open gap.',
                               advanced=True),
    }
    input_error = 'Wire RGB and depth from the same calibrated left or right wrist'
    argument_error = 'Invalid press point, depth, dwell or approach'
    verification = {'press_verified': False}

    def tool(self):
        descriptions = {
            'observe': 'Move to observation, close the empty active jaw and capture settled RGB-D. Returns metadata, not an image.',
            'press': 'Press vertically along -Z at the selected point with the closed jaw, hold, retract and return.'}
        properties = {
            'point_x': {'type': 'number', 'minimum': -1, 'maximum': 1, 'description': 'Image X, positive right.'},
            'point_y': {'type': 'number', 'minimum': -1, 'maximum': 1, 'description': 'Image Y, positive down.'},
            'press_depth_mm': {'type': 'number', 'minimum': 1, 'maximum': 10, 'default': 4},
            'hold_s': {'type': 'number', 'minimum': .1, 'maximum': 3, 'default': .5},
            'approach_m': {'type': 'number', 'minimum': .03, 'maximum': .12, 'default': .05}}
        return self._tool(descriptions, properties, (
            'TRON2 DACH: controlled closed-jaw press or tap on a stationary tabletop target (button, switch, latch or '
            'touch surface). Vertical -Z presses only. Use the calibrated left or right wrist. Confirm empty jaws, '
            'a clear path and safe contact. Observe first, then select a known point in the matching RGB view '
            '(centred coordinates in [-1,1]). Do not guess. One press within 30 s. Both actions require '
            'confirm_motion=true and ACP completion. Completion does not verify activation. Do not retry automatically.'))

    def _busy_reason(self):
        return self.adapter.pick_busy_reason(self)

    def _validate(self, action, args):
        validate_press_args(args)

    def _observation_moves(self, motion):
        return motion.observe_closed, motion.verify_observation_closed

    async def _execute(self, job, motion, args, obs):
        steps = plan_press(args, obs, job['binding'][0])
        job['state'] = 'pressing'
        await motion.press(obs, steps)
        return dict(press_motion_completed=True, return_completed=True)
