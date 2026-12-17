"""PiPER action choices and operator-facing errors."""

import re


def choice(title, pairs, default):
    return {"type": "string", "enum": [v for v, _ in pairs], "default": default,
            "title": title, "oneOf": [{"const": v, "title": label} for v, label in pairs]}


def public_error(error):
    message = str(error)
    if not re.search(r'[\u3400-\u9fff]', message):
        return message
    for fragment, english in (
            ('取消', 'The action was cancelled.'), ('超时', 'The action timed out; check the actual arm state.'),
            ('未确认到位', 'Gripper target was not reached; check for contact or obstruction.'),
            ('未更新', 'Device feedback is stale; check the CAN connection.'),
            ('正在执行', 'The arm or camera is busy; wait or use Stop.'),
            ('已停止', 'Arm control is stopped; start the card before retrying.'),
            ('连接', 'The CAN connection is unavailable.'),
            ('故障', 'The device reports a fault; check the robot.'),
            ('初始化', 'Arm preparation failed; check the actual robot state.'),
            ('夹爪', 'Gripper feedback or limits are invalid; check the gripper.'),
            ('限位', 'The requested motion exceeds effective limits.'),
            ('照片', 'Photo operation failed; check the image and camera settings.'),
            ('相机', 'Camera operation failed; check the camera settings.')):
        if fragment in message:
            return english
    return 'Device operation failed; check feedback and controller status.'
