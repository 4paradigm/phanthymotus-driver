"""Apply binary Hand control only inside the vendor Follow interpreter."""
import math

from vendor_recordings import GRIPPER_OPEN_WIDTH_M as HAND_OPEN

HAND_SPEED = .1
HAND_FORCE = 30.
GRASP_ON, GRASP_OFF = .35, .15
EPSILON_INNER = EPSILON_OUTER = .08


def install_gripper_goto(gripper_class=None, pb=None):
    if gripper_class is None:
        from polymetis import GripperInterface
        gripper_class = GripperInterface
    if pb is None:
        import polymetis_pb2 as pb

    def goto(self, width, speed, force, blocking=True):
        try:
            width = float(width)
        except (TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(width):
            return None
        backend = self.grpc_connection
        if not hasattr(self, "_fr3_follow_open_width"):
            maximum = HAND_OPEN
            try:
                measured = float(backend.GetState(pb.Empty(), timeout=2.).max_width)
                if math.isfinite(measured) and measured > 0:
                    maximum = min(HAND_OPEN, measured)
            except Exception:
                # Older servers may not report max_width; probe just once per instance.
                pass
            self._fr3_follow_open_width = maximum
        maximum = self._fr3_follow_open_width
        width = min(maximum, max(0., width))
        sent = getattr(self, "_fr3_follow_grasp", None)
        # Use equivalent width cutoffs to avoid subtraction noise at the boundaries.
        grasp = width < maximum * (1. - GRASP_OFF) if sent else width <= maximum * (1. - GRASP_ON)
        if grasp == sent:
            return None
        command = pb.GripperCommand(width=0. if grasp else maximum, speed=HAND_SPEED,
                                    force=HAND_FORCE, grasp=grasp,
                                    epsilon_inner=EPSILON_INNER if grasp else 0.,
                                    epsilon_outer=EPSILON_OUTER if grasp else 0.)
        command.timestamp.GetCurrentTime()
        result = backend.Goto(command, timeout=2.)
        self._fr3_follow_grasp = grasp
        return result

    gripper_class.goto = goto
