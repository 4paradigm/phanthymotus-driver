"""Tianyi domain-0 adapter. Created only for a confirmed, calibrated action."""
import math
import threading
import time

from press_button import CONFLICTS, Frame, Refused, finite, require
from weigh import (ARM_CMD_TOPIC, ARM_JOINT_IDS, ARM_STATUS_TOPIC, FORCE_TOPICS,
                   HAND_CMD_TOPICS, JOINT_LIMITS_DEG, POWER_STATUS_TOPIC, RATED_CURRENT_A)


def build_card(config, ros2, loco):
    from press_button import PressButtonPlugin
    cfg = config["press_button"]
    conflicts = [name for name in CONFLICTS if config.get(name, {}).get("enabled")]

    def make(profile):
        require(not conflicts, "exclusive_required",
                "仅限独占调试，须先禁用冲突插件 " + ", ".join(conflicts))
        require(loco is not None, "missing_base", "需要启用 loco_state 检查底盘")
        return RosIO(ros2.ctx_tianyi, loco, profile)

    return PressButtonPlugin(cfg, make)


class RosIO:
    # Conservative commissioning gates. They are not hardware safety ratings.
    MAX_AGE = {"joints": 0.10, "hand": 0.30, "power": 0.50, "force": 0.08}

    def __init__(self, context, loco, profile):
        self.context, self.loco, self.profile = context, loco, profile
        self.lock = threading.RLock()
        self.data = {}
        self.fault = None
        self.hold_inhibited = False
        self.node = self.executor = self.thread = None
        self.quit = threading.Event()

    def _receive(self, key, msg):
        with self.lock:
            try:
                if key == "power":
                    require(msg.is_power_on.data and not msg.is_estop.data
                            and not msg.is_remote_estop.data, "power_fault", "急停或未上电")
                    value = True
                elif key == "joints":
                    by_id = {s.name: s for s in msg.status}
                    rows = [by_id[i] for i in ARM_JOINT_IDS["right"]]
                    require(not any(s.error for s in rows), "motor_fault", "右臂电机故障")
                    angles = tuple(math.degrees(s.pos) for s in rows)
                    require(all(finite(s.speed) for s in rows) and
                            all(lo <= v <= hi for v, (lo, hi) in zip(angles, JOINT_LIMITS_DEG["right"])),
                            "joint_range", "关节数据异常")
                    value = angles, max(abs(s.speed) for s in rows)
                elif key == "hand":
                    values = dict(zip(msg.name, msg.position))
                    require(len(msg.name) == len(msg.position) == 6 and
                            all(finite(x) and 0 <= x <= 1 for x in msg.position),
                            "bad_hand", "手指反馈异常")
                    value = tuple((1 - values[str(i)]) * 100 for i in range(1, 7))
                else:
                    w = msg.wrench
                    value = tuple((v.x, v.y, v.z) for v in (w.force, w.torque))
                    require(math.hypot(*value[0]) < self.profile.absolute_n and
                            math.hypot(*value[1]) < self.profile.torque_nm, "overload", "腕部超限")
                seq = self.data.get(key, (0, 0))[1] + 1
                self.data[key] = (time.monotonic(), seq, value)
            except Exception as exc:
                self.data.pop(key, None)
                if key in ("power", "joints"):
                    # Keep a later emergency stop even when another fault was recorded first.
                    self.hold_inhibited = True
                if self.fault is None:
                    self.fault = exc if isinstance(exc, Refused) else Refused("bad_frame", key)

    def start(self, cancel):
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from bodyctrl_msgs.msg import CmdSetMotorPosition, MotorStatusMsg, PowerBoardKeyStatus
        from geometry_msgs.msg import WrenchStamped
        from sensor_msgs.msg import JointState

        node = self.node = Node("tianyi_press_button", context=self.context)
        for key, cls, topic in (
            ("joints", MotorStatusMsg, ARM_STATUS_TOPIC),
            ("power", PowerBoardKeyStatus, POWER_STATUS_TOPIC),
            ("hand", JointState, "/inspire_hand/state/right_hand"),
            ("force", WrenchStamped, FORCE_TOPICS["right"]),
        ):
            node.create_subscription(cls, topic, lambda msg, k=key: self._receive(k, msg), 1)
        self.arm_pub = node.create_publisher(CmdSetMotorPosition, ARM_CMD_TOPIC, 1)
        self.hand_pub = node.create_publisher(JointState, HAND_CMD_TOPICS["right"], 1)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)

        def spin():
            try:
                while not self.quit.is_set():
                    self.executor.spin_once(timeout_sec=0.02)
            finally:
                with self.lock:
                    self.hold_inhibited = True
                    self.fault = Refused("executor_stopped", "本体通信线程已停止")

        self.thread = threading.Thread(target=spin, daemon=True)
        self.thread.start()
        end = time.monotonic() + 3
        while time.monotonic() < end:
            require(not cancel.is_set(), "cancelled", "已取消")
            with self.lock:
                if self.fault:
                    raise self.fault
                if len(self.data) == 4 and self._connected():
                    return
            time.sleep(0.02)
        raise Refused("missing_feedback", "请检查右手、右腕力、关节、电源反馈和控制器连接")

    def _connected(self):
        return self.arm_pub.get_subscription_count() > 0 and self.hand_pub.get_subscription_count() > 0

    def _fresh(self, key):
        require(key in self.data and time.monotonic() - self.data[key][0] <= self.MAX_AGE[key],
                "stale_" + key, "本体反馈缺失或过期 " + key)
        return self.data[key][2]

    def read(self):
        state = self.loco.dispatch("read", {})
        stamp = (state or {}).get("sample_timestamps_ms", {}).get("speed")
        require(finite(stamp) and 0 <= time.time() * 1000 - stamp <= 250 and
                state.get("motion_status") == "stationary", "base_not_still", "底盘移动或速度反馈过期")
        with self.lock:
            if self.fault:
                raise self.fault
            require(self._connected(), "controller_missing", "手臂或手指控制器离线")
            self._fresh("power")
            angles, speed = self._fresh("joints")
            force, torque = self._fresh("force")
            return Frame(angles, speed, self._fresh("hand"), force, torque,
                         *(self.data[k][1] for k in ("force", "joints", "hand")))

    def _publish(self, publisher, msg):
        # Recheck under the same lock as the callbacks, just before publishing.
        with self.lock:
            if self.fault:
                raise self.fault
            for key in self.MAX_AGE:
                self._fresh(key)
            require(self._connected(), "controller_missing", "手臂或手指控制器离线")
            publisher.publish(msg)

    def hand(self, shape):
        from device import _inspire_hand_command
        self._publish(self.hand_pub, _inspire_hand_command(shape))

    def arm(self, pose):
        self._publish(self.arm_pub, self._arm_message(pose))

    @staticmethod
    def _arm_message(pose):
        from bodyctrl_msgs.msg import CmdSetMotorPosition, SetMotorPosition
        msg = CmdSetMotorPosition()
        for mid, deg in zip(ARM_JOINT_IDS["right"], pose):
            item = SetMotorPosition()
            item.name, item.pos = mid, math.radians(deg)
            item.spd, item.cur = 0.2, RATED_CURRENT_A[mid]
            msg.cmds.append(item)
        return msg

    def hold(self):
        # Best effort only. Never override a hardware stop or replay stale joints.
        with self.lock:
            if self.hold_inhibited or not self.arm_pub.get_subscription_count():
                return False
            self._fresh("power")
            angles, _ = self._fresh("joints")
            self.arm_pub.publish(self._arm_message(angles))
            return True

    def close(self):
        self.quit.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1)
            require(not self.thread.is_alive(), "spin_timeout", "通信线程未退出")
        if self.executor:
            self.executor.shutdown(timeout_sec=1)
        if self.node:
            self.node.destroy_node()
