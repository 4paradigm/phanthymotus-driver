"""Read the arm buffers; write targets only through arm_link.c."""
import ctypes, math, struct, time
def raw(path):
    with open(path, 'rb') as f: return f.read()
def names(b): return [b[349+257*i:349+257*i+b[349+257*i+256]].decode() for i in range(b[348])]
def stamp(b): s, n = struct.unpack_from('<iI', b, 80); return s + n / 1e9
def doubles(b, at): return list(struct.unpack_from('<7d', b, at))
SHM = '/dev/shm/shm_buffer_mc_%s_arm_joint_%s'
SUFFIX = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_roll', 'elbow_yaw', 'wrist_roll', 'wrist_pitch']
def state(path):
    for _ in range(20):                       # no lock taken: a torn read shows as two different copies
        a, b = raw(path), raw(path)
        if a[80:] == b[80:]: return {'stamp': stamp(a), 'names': names(a), 'q': doubles(a, 15776), 'v': doubles(a, 16256), 'effort': doubles(a, 17216)}
    raise RuntimeError('state_buffer_unsettled')
def command(path):
    b = raw(path)
    return {'stamp': stamp(b), 'names': names(b), 'mode': list(struct.unpack_from('<7b', b, 15769)), 'q': doubles(b, 15832)}
class Writer:
    def __init__(self, library, path):
        self.lib = ctypes.CDLL(library); self.lib.arm_open.restype = ctypes.c_void_p
        self.lib.arm_write.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double)]
        self.at = self.lib.arm_open(path.encode())
        if not self.at: raise RuntimeError('command_buffer_not_as_expected')
    def write(self, q): return self.lib.arm_write(self.at, (ctypes.c_double * 7)(*q))
def _ready_snapshot(side, now=None):
    s, c = state(SHM % (side, 'states')), command(SHM % (side, 'command')); now = now or time.time()
    want = [side[0].upper() + '_' + x + '_joint' for x in SUFFIX]
    if s['names'] != want or c['names'] != want: raise RuntimeError('joint_order_not_as_expected')
    if not 0 <= now - s['stamp'] < .05: raise RuntimeError('state_stale')
    if now - c['stamp'] < 1: raise RuntimeError('another_program_is_commanding_the_arm')
    if c['mode'] != [2] * 7: raise RuntimeError('arm_not_in_position_mode')
    if max(abs(a - b) for a, b in zip(s['q'], c['q'])) > math.radians(.1): raise RuntimeError('arm_not_at_its_target')
    return s, c


def ready(side, now=None):
    """The arm's own last target, if nobody else is commanding it and it stands there.

    A position change across a short interval is used as the rest test: the
    raw joint velocity fields carry occasional encoder noise above the old
    0.01 rad/s threshold even when the arm is still.
    """
    s, c = _ready_snapshot(side, now)
    before = list(s['q'])
    time.sleep(.15)
    s, c = _ready_snapshot(side)
    if max(abs(a - b) for a, b in zip(s['q'], before)) > math.radians(.1):
        raise RuntimeError('arm_moving')
    return s, c
