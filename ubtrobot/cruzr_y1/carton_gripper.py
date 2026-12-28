"""The clamp on each wrist of the Cruzr Y1: where it holds a box.

The clamp is the robot's own: a spring clamp that hangs from the wrist flange.
Its drawing (kept with the project as the gripper drawing) gives everything
from the centre of the face that meets the wrist flange, in the clamp's own
frame:

  x  towards the clamping line, where the top edge of a wall is meant to go:
     the centre of the tray's rubber pad, and of the finger above it, 26.3 mm
  y  towards the tray, which is down in the drawing: the top of the pad is
     126.9 mm that way, the underside of the spring-driven finger 34.3 mm
  z  along the flange axis, towards the clamp's back plate: the inner face of
     that plate is 50 mm that way; the clamp is 84.2 mm deep and 89.1 mm wide

The vendor's wrist model (the wrist_pitch_link mesh taken from the motion
board) has the four-hole face at 99.5 mm from the wrist pitch joint along the
link's local -X, the same on both arms. The clamp bolts onto that face, so its
z is the wrist link's local -X, and its clamping line is 99.5 + 4.5 + 50 mm
from the wrist joint: 154 mm, which a rule on the robot confirmed as 15 cm.

The top edge of a wall goes into the opening between the finger and the pad,
92.6 mm high; the finger presses it down onto the pad.

How the clamp sits on the wrist follows from how the robot stands when it is
ready to handle a box, the pose the factory calls box handling preparation,
as measured on the robot on 2026-12-24: the clamps hang below the wrists with
their trays up, 2.5 cm inboard of them, which is the 26.3 mm of the drawing.
So in that pose the clamp's y points down and its x inboard, and from the
wrist's orientation in that pose follows how the clamp is fixed to the wrist.
With that, where a clamp holds is known for any pose of its arm.

The left and the right clamps are mirror images: in the ready pose both hang
tray down with their clamping lines inboard, which the photographs taken on
2026-12-24 show. So the right clamp's y points the other way in its wrist
frame, and the collision model mirrors it there.
"""
from carton_kinematics import multiply_rotations, rotation_of, transpose, turned_by

CLAMPING_LINE_M = 0.0263
PAD_M = 0.1269
FINGER_M = 0.0343
BACK_PLATE_M = 0.050
DEPTH_M = 0.0842
WIDTH_M = 0.0891
HEIGHT_M = 0.1719
# From the wrist pitch joint to the face the clamp bolts onto (vendor wrist
# model), then the clamp's flange plate, then on to its spring line (drawing).
FLANGE_FACE_M = 0.0995
PLATE_M = 0.0045
SPRING_FROM_PLATE_M = 0.050
AXIAL_M = FLANGE_FACE_M + PLATE_M + SPRING_FROM_PLATE_M


def in_wrist(model, ready):
    """The clamp's axes as the wrist frame sees them, from the arm standing at `ready`.

    `ready` is the arm's joint values, raw URDF radians, for the pose in which
    the clamps hang below the wrists with their trays up. The answer is a
    rotation in columns: where each of the clamp's x, y and z points in the
    wrist frame.
    """
    wrist = rotation_of(model.forward(ready, 0.0))
    inward = (0.0, -1.0, 0.0) if model.names[0].startswith('L') else (0.0, 1.0, 0.0)
    down = (0.0, 0.0, -1.0)
    # The link's local -X, which is the way the clamp leaves the wrist.
    outward = tuple(-value for value in wrist[0])
    return multiply_rotations(transpose(wrist), [inward, down, outward])


def hold_in_wrist(fixed, axial_m=AXIAL_M):
    """Where a clamp holds, the top of its pad on the clamping line, seen from the wrist joint's centre."""
    return turned_by((CLAMPING_LINE_M, PAD_M, axial_m), fixed)


def hold_point(model, q, lift, fixed, axial_m=AXIAL_M):
    """Where a clamp holds, in metres from the robot's base, for the arm's joint values `q`."""
    wrist = model.forward(q, lift)
    offset = turned_by(hold_in_wrist(fixed, axial_m), rotation_of(wrist))
    return [wrist[i][3] + offset[i] for i in range(3)]


def axes_in_world(model, q, lift, fixed):
    """Where the clamp's x, y and z point for the arm's joint values `q`, as columns."""
    return multiply_rotations(rotation_of(model.forward(q, lift)), fixed)


def tray_level(axes):
    """Whether the clamp's tray is level, its pad facing up: its y within 5 degrees of straight down."""
    return axes[1][2] <= -0.996
