"""Unit 030 head RGB-D geometry. Distances are metres, optical axes right/down/forward."""

CALIBRATION_VERSION = 'cruzr_y1_030_handeye_20260428_v1'
HEAD_FRAME = 'head_front_rgbd_color_frame'
# Nominal wheel radius minus axle height in avatar_v1.urdf. The floor fit on
# one stationary unit is a cross-check only. Keep accuracy_validated false.
GROUND_OFFSET_M = 0.0762 - 0.047

# Native CameraInfo, checked against the head_front_rgbd hand-eye K.txt and dist.txt.
_K = (346.1806335449219, 0., 322.8657531738281, 0., 346.13494873046875,
      180.64019775390625, 0., 0., 1.)
_D = (0.005291562061756849, -0.04446958750486374, 0.00011823677050415426,
      0.00020730923279188573, 0.030948089435696602, 0., 0., 0.)


def _matches(values, expected, tolerance):
    return (isinstance(values, (list, tuple)) and len(values) == len(expected)
            and all(type(x) in (int, float) and ref - tolerance <= x <= ref + tolerance
                    for x, ref in zip(values, expected)))


def matches_head_optics(raw):
    """Gate this unit's calibration on the original, unpadded D2C camera profile."""
    return (isinstance(raw, dict) and isinstance(raw.get('header'), dict)
            and raw['header'].get('frame_id') == HEAD_FRAME
            and type(raw.get('width')) is int and raw['width'] == 640
            and type(raw.get('height')) is int and raw['height'] == 360
            and _matches(raw.get('k', raw.get('K')), _K, 5e-4)
            and _matches(raw.get('d', raw.get('D')), _D, 5e-8))


def head_matrix(lift_m):
    """Return ground-projected base_link <- registered color optical frame."""
    if type(lift_m) not in (int, float) or not -.35001 < lift_m < .40001:
        raise ValueError('head_lift_invalid')
    # URDF base_link <- prismatic_link is a translation along +Z. The factory
    # head_front_rgbd_to_torso quaternion already includes the optical rotation.
    # See /etc/walker/calibration/hand_eye_data/head_front_rgbd_transform.yaml
    # and /etc/robot/motion-dc/config/handeye_calib_result_middle_camera.json.
    x, y, z, w = (0.65025456591530462, -0.64260493524791851,
                  0.28673252995281584, -0.28637798967129913)
    tx = 0.0864 + 0.096979956761865993
    ty = 0.0092681067719796624
    tz = GROUND_OFFSET_M + 0.875 + lift_m + 0.30233938638752678
    return [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w), tx],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w), ty],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y), tz],
        [0., 0., 0., 1.],
    ]
