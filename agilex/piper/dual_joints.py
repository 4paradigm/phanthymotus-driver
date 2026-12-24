"""Two existing PiPER receivers, one time-aligned skeleton and common base."""
import math
import re
import time
import xml.etree.ElementTree as ET

from agilex.piper.intent_monitor import IntentMonitor, add_intent_monitor
from agilex.piper.monitor import JOINT_NAMES, RESOURCE_DIR, PiperMonitorPlugin
from agilex.piper.runtime import PiperRuntime

SIDES = ('left', 'right')
NAMES = [side + '_' + name for side in SIDES for name in JOINT_NAMES]
MAX_AGE_MS = 200
MAX_SKEW_MS = 50


def paired_stamp(stamps):
    oldest, newest = min(stamps), max(stamps)
    now = time.time() * 1000
    if newest - oldest > MAX_SKEW_MS or newest > now or now - oldest > MAX_AGE_MS:
        raise RuntimeError('Stale or unsynchronized PiPER pair')
    return int(oldest)


def pair_model(config):
    # Use the original kinematic chain, not the monitor's display transforms.
    source = ET.parse(RESOURCE_DIR / 'upstream' / 'piper_description.urdf')
    root = ET.Element('robot', name='piper_pair')
    ET.SubElement(root, 'link', name='world')
    origins = []
    for side in SIDES:
        pose = config.get(side + '_xyz_rpy')
        if (not isinstance(pose, list) or len(pose) != 6 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in pose)):
            raise ValueError(f'{side}_xyz_rpy requires calibrated [x,y,z,roll,pitch,yaw] in m/rad')
        origins.append(pose[:3])
        prefix = side + '_'
        base = prefix + 'base_link'
        ET.SubElement(root, 'link', name=base)
        mount = ET.SubElement(root, 'joint', name=prefix + 'mount', type='fixed')
        ET.SubElement(mount, 'parent', link='world')
        ET.SubElement(mount, 'child', link=base)
        ET.SubElement(mount, 'origin', xyz=' '.join(map(str, pose[:3])), rpy=' '.join(map(str, pose[3:])))
        parent = 'base_link'
        for name in JOINT_NAMES:
            joint = source.find(f"joint[@name='{name}']")
            if joint.get('type') != 'revolute' or joint.find('parent').get('link') != parent:
                raise ValueError('PiPER URDF chain mismatch')
            parent = joint.find('child').get('link')
            ET.SubElement(root, 'link', name=prefix + parent)
            copy = ET.fromstring(ET.tostring(joint))
            copy.set('name', prefix + name)
            for tag in ('parent', 'child'):
                copy.find(tag).set('link', prefix + joint.find(tag).get('link'))
            root.append(copy)
        # Same reference as the previous figure-eight: midpoint of the finger origins.
        tcp = prefix + 'tcp'
        ET.SubElement(root, 'link', name=tcp)
        fixed = ET.SubElement(root, 'joint', name=prefix + 'tool_mount', type='fixed')
        ET.SubElement(fixed, 'parent', link=prefix + parent)
        ET.SubElement(fixed, 'child', link=tcp)
        ET.SubElement(fixed, 'origin', xyz='0 0 0.1358')
    if origins[0] == origins[1]:
        raise ValueError('Both PiPER bases cannot occupy the same position')
    return ET.tostring(root, encoding='unicode')


def display_model(single_xml, pair_xml):
    """Keep the original renderer shells out of the IK collision model."""
    robot = ET.Element('robot', name='piper_pair_display')
    ET.SubElement(robot, 'link', name='world')
    pair = ET.fromstring(pair_xml)
    for side in SIDES:
        prefix = side + '_'
        mount = pair.find(f"joint[@name='{prefix}mount']")
        mount.find('child').set('link', prefix + 'dummy_link')
        robot.append(mount)
        for item in ET.fromstring(single_xml):
            item.set('name', prefix + item.get('name'))
            if item.tag == 'joint':
                for tag in ('parent', 'child'):
                    link = item.find(tag)
                    link.set('link', prefix + link.get('link'))
            robot.append(item)
    return ET.tostring(robot, encoding='unicode')


class PairMonitor(PiperMonitorPlugin):
    def __init__(self, left, right, namespace, ros2, xml):
        super().__init__(left.read_monitor_snapshot, namespace=namespace + '/piper',
                         device_name='PiPER pair', ros2=ros2, publish_parameters=False, language='en')
        self._model = display_model(self._model, xml)
        self.right = right

    def _sample(self, generation=None):
        frame = super()._sample(generation)
        left = frame['skeleton']
        right = self.right.monitor.read()['skeleton']
        frame['skeleton'] = None
        if left and right:
            try:
                stamp = paired_stamp([left['timestamp_ms'], right['timestamp_ms']])
            except RuntimeError:
                return frame
            items = left['joints'] + right['joints']
            frame['skeleton'] = dict(left, timestamp_ms=stamp, joints=[
                dict(item, idx=i, name=NAMES[i]) for i, item in enumerate(items)])
        return frame


class PairJoints(IntentMonitor):
    def info(self):
        result = super().info()
        result['right_connection_error'] = self.monitor.right.info()['connection_error']
        return result

    def get_tools(self):
        joints, model = super().get_tools()
        joints.update(title='PiPER Dual Joints', description='Measured left then right, 12 joints in radians at 10 Hz.')
        return [joints, model]

    def start(self):
        self.monitor.right.start()
        try:
            return super().start()
        except Exception:
            self.monitor.right.stop()
            raise

    def stop(self):
        self.monitor.right.stop()
        return super().stop()


def dual_plugins(left, config, namespace, ros2):
    from agilex.piper.arm_servo import ArmServo
    pair = config['dual_arm']
    buses = [config.get('can_interface'), pair.get('right_can_interface')]
    if (config.get('can_transport', 'socketcan') != 'socketcan' or buses[0] == buses[1] or
            not all(isinstance(b, str) and re.fullmatch(r'[\w.-]{1,15}', b) for b in buses)):
        raise ValueError('Two distinct SocketCAN interfaces are required')
    xml = pair_model(pair)
    right_config = dict(config, can_interface=buses[1], data_dir=str(left.data_dir / 'right'))
    right = PiperRuntime(right_config, namespace + '_right', ros2)
    # Reuse the read-only auto-connect worker without publishing a second topic.
    receiver = add_intent_monitor([right], right_config, None, joints_card=True)[1]
    monitor = PairMonitor(left, receiver, namespace, ros2, xml)
    left.monitor_service = PairJoints(left, monitor, auto_connect=True, joints_card=True)
    return [left, left.monitor_service, ArmServo((left, right), namespace, ros2, xml, pair)]
