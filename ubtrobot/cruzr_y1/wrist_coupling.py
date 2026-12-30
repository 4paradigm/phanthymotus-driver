"""The wrist roll (J6) against wrist pitch (J7) range the factory planner enforces.

Read from /etc/robot/motion-dc/joint_limits.toml of this Y1 on 2026-12-24; the
right arm's table is the same with the pitch negated. Each row is (roll
degrees, lowest pitch degrees, highest pitch degrees) and the tightest row
around the roll range is used, so a step between two rows is not let through
that either row forbids. The factory planner enforces such a coupling; that it
uses these very rows is not proved, so this check adds to the factory's and
does not replace it.
"""
WRIST_COUPLING = (
    (-57, -36, 26), (-55, -37, 27), (-50, -40, 29), (-45, -45, 31), (-40, -49, 34), (-35, -55, 36),
    (-30, -61, 40), (-25, -68, 44), (-20, -77, 49), (-15, -86, 84), (-10, -84, 84), (-5, -84, 84),
    (5, -84, 84), (10, -84, 84), (15, -84, 84), (20, -77, 84), (25, -69, 83), (30, -62, 73),
    (35, -55, 65), (40, -50, 57), (45, -45, 51), (50, -41, 46), (55, -37, 41), (57, -35, 39))


def wrist_coupling_ok(arm, before, after):
    """Whether the wrist keeps to WRIST_COUPLING all the way between two sets of seven angles.

    Takes the tightest rows around the whole way, so nothing between two rows
    or two samples is let through that a row next to it forbids. Angles are in
    degrees, shoulder to wrist; the right arm mirrors the pitch.
    """
    low, high = sorted((before[5], after[5]))
    if low < WRIST_COUPLING[0][0] or high > WRIST_COUPLING[-1][0]:
        return False
    first = max(i for i, row in enumerate(WRIST_COUPLING) if row[0] <= low)
    last = min(i for i, row in enumerate(WRIST_COUPLING) if row[0] >= high)
    rows = WRIST_COUPLING[min(first, last):max(first, last) + 1]
    sign = 1 if arm == 'left' else -1
    return all(max(row[1] for row in rows) <= sign * angles[6] <= min(row[2] for row in rows)
               for angles in (before, after))
