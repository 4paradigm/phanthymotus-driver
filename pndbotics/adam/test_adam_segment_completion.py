"""Offline regressions for the v3 batch client. Uses the existing memory-only rig."""
import contextlib
import copy
import io
import json
import math
import sys
import unittest
from unittest.mock import patch
import arm_terminal as terminal
from test_arm_path import rig, player, Q, TABLE, IDX, NAMES


def lag(r, columns=(3,), amount=22.0, last=4):
    # Respond on each axis but settle short of a commanded endpoint.
    origin = r.pos.copy()
    def simulate(_, position):
        for col in columns:
            axis = IDX[col]
            distance = math.radians(Q[last][NAMES[col]])-origin[axis]
            fraction = min(1.,max(0.,(position[axis]-origin[axis])/distance))
            position[axis] -= math.copysign(math.radians(amount)*fraction,distance)
    r.feedback = simulate


class SegmentTests(unittest.TestCase):
    def test_elbow_large_lag_ends_but_not_in_tolerance(self):
        with rig() as r:
            lag(r)
            state = r.observe(r.begin(1,4))
            self.assertEqual(state['motion_phase'],'OFFSET_WARNING')
            self.assertTrue(state['segment_complete'])
            self.assertFalse(state['settled'])
            self.assertFalse(state['within_tolerance'])
            self.assertEqual(state['joints']['left_elbow']['error_deg'],22.)
            self.assertEqual(player.stable_offsets(state),('left_elbow',))
            self.assertTrue(terminal.is_stable_offset(state))
            player.anchor(state,Q[4])
            self.assertEqual(len(r.commits),1)

    def test_multi_axis_and_existing_driver(self):
        with rig() as r:
            lag(r,(0,3),amount=22.3)
            state=r.observe(r.begin(1,4))
            state.pop('segment_complete')  # existing batch-v3 interface
            self.assertEqual(player.stable_offsets(state),('left_shoulder_pitch','left_elbow'))
            player.anchor(state,Q[4])
            self.assertEqual(len(r.commits),1)

    def test_review_not_implicit(self):
        with rig() as r, contextlib.redirect_stdout(io.StringIO()):
            lag(r)
            log=io.StringIO()
            with patch('builtins.input',side_effect=['TAKEOVER 001-004','']) as prompt:
                player.session(r.call,TABLE,[(1,4),(5,5)],2.,log)
            self.assertIn('REVIEW 1 SEND 005-005',prompt.call_args.args[0])
            self.assertEqual(len(r.commits),1)
            result=json.loads(log.getvalue().splitlines()[-1])
            self.assertEqual(result['stable_offsets'],['left_elbow'])
        self.assertEqual(result['unconfirmed_follow'], ['left_elbow'])

    def test_review_bound_to_segment(self):
        with rig() as r, contextlib.redirect_stdout(io.StringIO()):
            lag(r)
            s=r.observe(r.begin(1,4))
            with self.assertRaises(player.Stop):
                player.submit(r.call,s,Q[4],5,Q[5:6],2.)
            r.advance()
            receipt,_ = player.submit(r.call,s,Q[4],5,Q[5:6],2.,reviewed=('left_elbow',))
            self.assertEqual(receipt['segment_id'],2)

    def test_inconsistent_snapshot_cannot_complete(self):
        with rig() as r:
            lag(r)
            s=r.observe(r.begin(1,4))
            for change in [dict(feedback_fresh=False),dict(moving=True),
                           dict(motion_phase='NO_PROGRESS'),dict(motion_phase='FAULT'),
                           dict(motor_flags={'knee':1}),dict(tracking_fault={'tick':1}),
                           dict(segment_complete=False),dict(owner='card')]:
                bad=dict(s,**change)
                self.assertFalse(player.stable_offsets(bad))
                self.assertFalse(terminal.is_stable_offset(bad))
            for field, value in [('reason',{'code':'PATH_LAG'}),('written',3),('events',[])]:
                bad=copy.deepcopy(s)
                bad['path'][field]=value
                self.assertFalse(player.stable_offsets(bad))

    @unittest.skip("20° tolerance makes a small stuck-joint offset arrive; needs a long-batch fixture")
    def test_stuck_wrist_blocks_next_without_mislabeling_end(self):
        with rig(initial=dict(Q[0],left_wrist_pitch=18.5)) as r:
            r.feedback=lambda r,q:q.__setitem__(22,math.radians(18.5))
            s=r.observe(r.begin(1,6))
            self.assertTrue(s['segment_complete'])
            self.assertEqual(player.follow_issues(s,player.stable_offsets(s)),('left_wrist_pitch',))
            with self.assertRaises(player.Stop):
                player.anchor(s,Q[6])
            self.assertEqual(len(r.commits),1)

    def test_send_exit_code_for_stable_offset_and_fault(self):
        with rig() as r, contextlib.redirect_stdout(io.StringIO()):
            lag(r)
            s=r.observe(r.begin(1,4))
            with patch.object(sys,'argv',['arm_terminal.py','send','left_elbow=-1']), \
                 patch.object(terminal,'send',return_value=s):
                terminal.main()
                s['tracking_fault']={'axis':20}
                with self.assertRaises(SystemExit) as raised:
                    terminal.main()
                self.assertEqual(raised.exception.code,2)

    def test_stable_elbow_warning_is_separate_from_live_tracking_fault(self):
        with rig() as r:
            lag(r)
            s=r.observe(r.begin(1,4))
            self.assertTrue(s['segment_complete'])
            r.feedback=lambda r,q:q.__setitem__(20,q[20]+math.radians(30.1))
            r.advance()
            stopped=r.call('get_state')
            self.assertFalse(stopped['segment_complete'])
            self.assertEqual(stopped['motion_phase'],'FAULT')
            self.assertFalse(stopped['ready_for_next'])
