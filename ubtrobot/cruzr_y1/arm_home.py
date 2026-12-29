"""The factory Arms down pose of the two arms, in the card's joint order.

These are the values in the Y1 avatar/avatar_downward MetaMove preset
(-1.32, -0.13, 0, ... rad and its mirror), kept in degrees for the direct
position-control path. They are a pose, not a hardware zero calibration.
"""

HOME_DEGREES = {
    'left': (-75.6304, -7.4485, 0.0, 0.0, 0.0, 0.0, 0.0),
    'right': (75.6304, -7.4485, 0.0, 0.0, 0.0, 0.0, 0.0),
}
