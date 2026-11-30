"""Draw the start check on the existing Monitor image/JPEG renderer."""


STATES = {
    'ready': 'READY',
    'not_ready': 'NOT READY',
    'settling': 'WAITING FOR STABLE FEEDBACK',
    'unavailable': 'UNAVAILABLE',
}
ROW_LABELS = {'in_tolerance': 'OK', 'outside_tolerance': 'Outside', 'unavailable': 'No data'}


def signed(value):
    return '--' if value is None else f'{value:+.3f}'


def explain(blocker):
    side = blocker.get('side', '').title()
    reason = blocker['code']
    if reason == 'outside_tolerance':
        name = blocker['name']
        unit = 'mm' if name == 'gripper' else 'deg'
        return f'{side} {name} {signed(blocker["deviation"])} {unit}'
    if reason == 'feedback_unavailable':
        return f'{side} feedback missing or stale'
    if reason == 'feedback_unsynchronized':
        return 'Feedback timestamps do not align'
    if reason == 'controller_status':
        return f'{side} controller or gripper reports an abnormal state'
    return reason.replace('_', ' ')


def render_dashboard(status):
    import cv2
    import numpy as np

    width, height = 900, 390
    ink, muted = (39, 34, 26), (99, 86, 71)
    green, amber, red = (68, 112, 25), (22, 107, 167), (49, 48, 171)
    image = np.full((height, width, 3), (247, 246, 243), dtype=np.uint8)

    def text(value, x, y, scale=0.48, color=ink, weight=1):
        cv2.putText(image, str(value), (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                    color, weight, cv2.LINE_AA)

    readiness = status['readiness']
    status_color = {'ready': green, 'not_ready': red, 'settling': amber}.get(readiness, muted)
    text('PiPER Dual-Arm Start Readiness', 22, 36, 0.83, weight=2)
    text(f'Profile: {status["profile"]}', 23, 62, color=muted)
    text(STATES[readiness], 23, 93, 0.63, status_color, 2)
    blockers = status['blockers']
    if blockers:
        details = ' | '.join(explain(blocker) for blocker in blockers[:2])
        if len(blockers) > 2:
            details += f' | +{len(blockers) - 2} more'
    else:
        details = 'Both followers and grippers are within tolerance' if status['ready'] else 'Waiting for fresh samples'
    text(details, 23, 117, 0.48, status_color)

    for index, (side, arm) in enumerate(status['arms'].items()):
        x = 15 + index * 443
        cv2.rectangle(image, (x, 135), (x + 427, 375), (255, 255, 255), -1)
        text(f'{side.title()} follower', x + 12, 162, 0.62, weight=2)
        age = arm['feedback_age_ms']
        subtitle = 'No fresh feedback' if age is None else f'Oldest retained sample {age} ms'
        text(subtitle, x + 12, 182, 0.40, muted)
        columns = (12, 64, 126, 194, 265, 347)
        for offset, label in zip(columns, ('Item', 'Target', 'Actual', 'Delta', 'Tolerance', 'Result')):
            text(label, x + offset, 205, 0.43, muted)
        for row_index, row in enumerate((*arm['joints'], arm['gripper'])):
            y = 228 + row_index * 21
            result = row['state']
            color = red if result == 'outside_tolerance' else muted if result == 'unavailable' else ink
            if result == 'outside_tolerance':
                cv2.rectangle(image, (x + 5, y - 14), (x + 421, y + 4), (233, 236, 255), -1)
            name = row['name']
            unit = 'mm' if name == 'gripper' else 'deg'
            for offset, value in zip(columns, (
                'Grip' if name == 'gripper' else name,
                f'{row["target"]:.3f}',
                '--' if row['actual'] is None else f'{row["actual"]:.3f}',
                signed(row['deviation']),
                f'{row["tolerance"]:g} {unit}',
                ROW_LABELS[result],
            )):
                text(value, x + offset, y, 0.43, color)
        text('Joint angles in deg / Gripper opening in mm', x + 12, 368, 0.37, muted)

    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if not ok:
        raise RuntimeError('Could not encode the readiness dashboard')
    return encoded.tobytes()
