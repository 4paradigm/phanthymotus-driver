from pathlib import Path
from time import monotonic_ns
from types import SimpleNamespace
from unittest import TestCase, mock

import numpy as np

from arm_sdk import ArmSdkChannel, WEIGHT_MOTOR_ID
from pose2control.execution import JointExecution
from pose2control.joints import G1_MOTORS, JOINTS, TARGET_SCHEMA
from pose2control.sdk import SdkG1


class SdkExecutionTest(TestCase):
    def setUp(self):
        self.motors = [SimpleNamespace(q=.001*i, dq=0, mode=1) for i in range(35)]
        sample = SimpleNamespace(sampled_ns=monotonic_ns(),
                                 message=SimpleNamespace(motor_state=self.motors))
        self.state = mock.Mock()
        self.state.snapshot.return_value = sample
        self.channel = ArmSdkChannel(send_crc=False, grippers=False, waist=True,
                                     driven_arm_ids=G1_MOTORS[1:], driven_waist_names=("yaw",))
        self.wire = mock.Mock()
        self.wire.Write.return_value = True
        self.channel.open = mock.Mock()
        self.channel._arm_pub = self.wire
        self.commands = [SimpleNamespace(q=0.) for _ in range(35)]
        self.channel._message = SimpleNamespace(motor_cmd=self.commands)
        urdf = Path(__file__).resolve().parents[1] / "resource/g1_23dof.urdf"
        self.robot = SdkG1(self.state, self.channel, urdf)
        self.session = JointExecution(self.robot)
        self.session.bind(True)
        self.packet = {"schema": TARGET_SCHEMA, "timestamp_s": 1., "joint_names": list(JOINTS),
                       "position_rad": [.15]*len(JOINTS)}
        self.session.receive(self.packet, 1.)

    def test_sdk_joint_order_and_ownership(self):
        self.wire.Write.assert_not_called()
        self.session.engage(1.)
        self.session.tick(1.02, .02)
        self.wire.Write.assert_called_once()
        np.testing.assert_allclose([self.commands[i].q for i in G1_MOTORS],
                                   [self.motors[i].q + .02 for i in G1_MOTORS])
        self.assertTrue(all(c.q == 0 for i, c in enumerate(self.commands)
                            if i not in (*G1_MOTORS, WEIGHT_MOTOR_ID)))
        self.session.pause("operator_pause")
        self.session.tick(1.04, .02)
        self.wire.Write.assert_called_once()
        with mock.patch("arm_sdk.time.sleep"):
            self.session.stop()
        self.assertEqual(self.commands[WEIGHT_MOTOR_ID].q, 0)
        self.wire.Close.assert_called_once()
        self.assertEqual(self.session.state, "idle")

    def test_invalid_feedback_prevents_claim_and_stale_feedback_pauses(self):
        self.motors[G1_MOTORS[0]].mode = 0
        with self.assertRaisesRegex(ValueError, "joint_disabled"):
            self.session.engage(1.)
        self.channel.open.assert_not_called()
        self.motors[G1_MOTORS[0]].mode = 1
        self.session.engage(1.)
        self.state.snapshot.return_value = None
        self.session.tick(1.02, .02)
        self.assertEqual(self.session.reason, "feedback_stale")
        self.wire.Write.assert_not_called()

    def test_failed_handback_remains_paused_and_can_retry_stop(self):
        self.session.engage(1.)
        self.wire.Write.return_value = False
        with mock.patch("arm_sdk.time.sleep"), self.assertRaisesRegex(RuntimeError, "Write returned False"):
            self.session.stop()
        self.assertEqual(self.session.state, "paused")
        self.wire.Close.assert_not_called()
        self.wire.Write.return_value = True
        with mock.patch("arm_sdk.time.sleep"):
            self.session.stop()
        self.assertEqual(self.session.state, "idle")
