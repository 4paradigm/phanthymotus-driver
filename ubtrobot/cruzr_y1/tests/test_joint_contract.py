"""Native/ROS lift aliases and conservative bounds; never move real hardware."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from cards import ModelPlugin, MotionGate
from joint_contract import lift_limits, lift_identity
from lift import LiftPlugin
from native_backend import NativeBackend
from reader_process import ReaderProcess


def model(low='-.1', high='.2', kind='prismatic', name='prismatic_joint'):
    return f'<robot><joint name="{name}" type="{kind}"><limit lower="{low}" upper="{high}"/></joint></robot>'


def rpc():
    result = Mock()
    def call(board, service, method, args=None):
        if method == 'GetJointIds':return {'ok':{'value':['joint-torso-lift']}}
        if method == 'ObserveStates':return {'current':{'states':[{'joint_id':'joint-torso-lift','position':.38}]}}
        return {}
    result.call.side_effect = call
    return result


class LiftContractTests(unittest.TestCase):
    def test_default_card_model_and_worker_share_alias_and_narrower_limits(self):
        model_card = ModelPlugin({})
        worker = Mock()
        card = LiftPlugin({'direct_min_position_m':-.4,'direct_max_position_m':.43}, worker, MotionGate(), model_card.urdf)
        props = card.get_tool()['inputSchema']['properties']['position_m']
        self.assertEqual((-.35,.4),(props['minimum'],props['maximum']))
        for target in (.42,-.38,.5,float('nan')):
            self.assertEqual('error',card.dispatch('set_position',{'position_m':target,'confirm_motion':True})['state'])
        worker.call.assert_not_called()
        transport = rpc();backend = NativeBackend(Mock(),transport,Mock())
        for target in (.42,-.38,.5,float('nan'),True):
            with self.assertRaises(ValueError):backend.call('lift.set_target',{'target_height':target})
        self.assertFalse(any(c.args[2]=='SetTargets' for c in transport.call.call_args_list))
        status = backend.call('lift.status',{})
        self.assertEqual('prismatic_joint',status['joint_id'])
        self.assertEqual('joint-torso-lift',status['native_joint_id'])
        self.assertEqual(.38,status['position'])
        self.assertEqual([-.35,.4],status['limits_m'])
        self.assertEqual(lift_identity(),model_card.dispatch('model',{})['lift_joint_mapping'])
        backend.skills.assert_factory_idle = Mock()
        for bound in (-.35,.4):backend.call('lift.set_target',{'target_height':bound})
        targets=[c.args[3]['targets'][0] for c in transport.call.call_args_list if c.args[2]=='SetTargets']
        self.assertEqual([{'joint_id':'joint-torso-lift','position':-.35},
                          {'joint_id':'joint-torso-lift','position':.4}],targets)

    def test_configuration_and_custom_model_can_only_narrow_hardware_range(self):
        worker=Mock()
        card=LiftPlugin({'direct_min_position_m':-.05,'direct_max_position_m':.5},worker,MotionGate(),model())
        self.assertEqual((-.05,.2),(card.low,card.high))
        self.assertEqual((-.4,.43),lift_limits(model('-1','1')))
        for source in ('<robot/>',model(kind='revolute'),model('nan'),model('.3','.2'),model('.5','.6'),'<robot'):
            disabled=LiftPlugin({},worker,MotionGate(),source)
            self.assertIsNotNone(disabled.limit_error)
            self.assertEqual('error',disabled.dispatch('start',{})['state'])
            self.assertEqual('error',disabled.dispatch('set_position',{'position_m':0,'confirm_motion':True})['state'])
        worker.call.assert_not_called()

    def test_model_override_reaches_reader_and_worker_enforces_it(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'robot.urdf';path.write_text(model())
            with patch.dict(os.environ,{},clear=True):
                reader=ReaderProcess({'plugins':{'model':{'urdf_path':str(path)}}})
            self.assertEqual(str(path),reader.env['CRUZR_Y1_URDF_PATH'])
            transport=rpc();backend=NativeBackend(Mock(),transport,Mock())
            with patch.dict(os.environ,{'CRUZR_Y1_URDF_PATH':str(path)}):
                with self.assertRaises(ValueError):backend.call('lift.set_target',{'target_height':.3})
                # A measured out-of-bounds pose remains visible, but cannot be
                # echoed as an unchecked hold SetTargets command.
                status=backend.call('lift.status',{})
                self.assertFalse(status['within_limits'])
                with self.assertRaises(ValueError):backend.call('lift.hold',{})
            self.assertFalse(any(c.args[2]=='SetTargets' for c in transport.call.call_args_list))
