"""Draw the start check on the existing Monitor image/JPEG renderer."""


STATES = {
    'ready': 'READY',
    'not_ready': 'NOT READY',
    'settling': 'WAITING FOR STABLE FEEDBACK',
    'unavailable': 'UNAVAILABLE',
}
def signed(value):
    return '--' if value is None else f'{value:+.2f}'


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
        return f'{side} controller or gripper fault'
    return reason.replace('_', ' ')


def render_dashboard(status):
    import cv2
    import numpy as np

    width, height = 760, 575
    ink, muted = (34, 30, 24), (91, 78, 64)
    green, amber, red = (55, 94, 23), (15, 80, 139), (35, 37, 160)
    image = np.full((height, width, 3), (249, 247, 243), dtype=np.uint8)

    def text(value, x, y, scale=0.82, color=ink, weight=2):
        cv2.putText(image, str(value), (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                    color, weight, cv2.LINE_AA)

    readiness = status['readiness']
    status_color = {'ready': green, 'not_ready': red, 'settling': amber}.get(readiness, muted)
    text('PiPER Dual-Arm Start Pose', 18, 38, 1.1)
    text(STATES[readiness], 18, 83, 1.05, status_color)
    blockers = status['blockers']
    if blockers:
        details = explain(blockers[0])
        if len(blockers) > 1:
            details += f'  (+{len(blockers) - 1} more)'
    else:
        details = 'All joints and grippers in tolerance' if status['ready'] else 'Waiting for fresh samples'
    text(details, 18, 113, 0.72, status_color)
    arms = status['arms']
    left = arms['left']
    text('Axis', 18, 163, color=muted)
    for i, side in enumerate(('left', 'right')):
        arm = arms[side]
        age = arm['feedback_age_ms']
        x = 112 + 323 * i
        age_label = 'no data' if age is None else f'{age} ms'
        text(f'{side.title()}  {age_label}', x, 158, 0.88)
        columns = (8, 108, 208)
        for offset, label in zip(columns, ('Target', 'Actual', 'Delta')):
            text(label, x + offset, 194, 0.73, muted)
        for j, row in enumerate((*arm['joints'], arm['gripper'])):
            y = 235 + 42 * j
            error = row['state'] == 'outside_tolerance'
            background = (230, 228, 255) if error else (255, 255, 255) if j % 2 else (244, 241, 235)
            cv2.rectangle(image, (x, y - 29), (x + 307, y + 9), background, -1)
            actual = '--' if row['actual'] is None else f'{row["actual"]:.2f}'
            for offset, value in zip(columns, (f'{row["target"]:.2f}', actual, signed(row['deviation']))):
                text(value, x + offset, y, 0.72, red if error else ink)
    for j, row in enumerate((*left['joints'], left['gripper'])):
        text('Grip' if row['name'] == 'gripper' else row['name'], 18, 235 + 42 * j)
    text(f'Tolerance: {left["joints"][0]["tolerance"]:g} deg / {left["gripper"]["tolerance"]:g} mm'
         '    Red: outside tolerance', 18, 537, 0.64, muted)
    text(f'Profile: {status["profile"]}', 18, 561, 0.53, muted, 1)

    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise RuntimeError('Could not encode the readiness dashboard')
    return encoded.tobytes()
