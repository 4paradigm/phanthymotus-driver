"""Conservative G1-23 waist yaw demonstration using official rt/arm_sdk.

Tested offline only. Machine types 4/10 only; standing locomotion FSM 500.
Requires sole ownership of arm_sdk: stop Motus arm/teleop/servo/pointing tasks.
Also holds BOTH ARMS at their starting joint positions because arm_sdk ownership
is shared, not a waist-only channel. No lowcmd or leg commands are published.
Relative yaw +/-15 degrees, <=5 degrees/s. Returns to start, then fades ownership.
These are software test bounds, not a manufacturer guarantee of safe movement.
"""
import argparse
import math
import threading
import time

WAIST = 12
ARMS = (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
JOINTS = (WAIST,) + ARMS


def validate(angle, hold):
    if not math.isfinite(angle) or abs(angle) > 15:
        raise ValueError('relative angle must be within [-15, 15] degrees')
    if not math.isfinite(hold) or not 0 <= hold <= 5:
        raise ValueError('hold must be within [0, 5] seconds')


def smooth(a, b, t):
    t = max(0., min(1., t))
    return a + (b-a)*(3*t*t-2*t*t*t)


class WaistYaw:
    def __init__(self, interface):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        ChannelFactoryInitialize(0, interface)
        self.lock = threading.Lock()
        self.sample = None
        self.source_tick = None
        self.cmd = unitree_hg_msg_dds__LowCmd_()
        self.crc = CRC()
        self.weight = 0.
        self.last_q = None
        self.publisher = ChannelPublisher('rt/arm_sdk', LowCmd_)
        self.publisher.Init()
        self.subscriber = ChannelSubscriber('rt/lowstate', LowState_)
        self.subscriber.Init(self.receive, 1)
        self.loco = LocoClient(); self.loco.SetTimeout(1.); self.loco.Init()
        self.last_mode_check = -float('inf')

    def receive(self, msg):
        with self.lock:
            tick = getattr(msg, 'tick', None)
            if tick is None or tick == self.source_tick:
                return
            self.source_tick = tick
            self.sample = (time.monotonic(), int(msg.mode_machine),
                           {i: (float(msg.motor_state[i].q),
                                float(msg.motor_state[i].dq),
                                int(msg.motor_state[i].mode)) for i in JOINTS},
                           tuple(float(x) for x in msg.imu_state.rpy))

    def feedback(self):
        with self.lock:
            sample = self.sample
        if sample is None or time.monotonic()-sample[0] > .2:
            raise RuntimeError('lowstate missing/stale; no automatic motion retry')
        _, machine, joints, rpy = sample
        if machine not in (4, 10):
            raise RuntimeError('only verified layout G1-23 machine type 4/10 is supported')
        if any(not math.isfinite(v) for pair in joints.values() for v in pair[:2]):
            raise RuntimeError('invalid joint feedback')
        if any(pair[2] == 0 for pair in joints.values()):
            raise RuntimeError('a required waist/arm motor is not enabled')
        if len(rpy) < 3 or not all(math.isfinite(v) for v in rpy) or max(abs(rpy[0]),abs(rpy[1])) > math.radians(10):
            raise RuntimeError('torso tilt exceeds test bound')
        return joints

    def check_mode(self):
        if time.monotonic()-self.last_mode_check >= .5:
            ret, fsm = self.loco.GetFsmId()
            if ret != 0 or fsm != 500:
                raise RuntimeError('requires standing locomotion FSM 500; script never switches mode')
            self.last_mode_check = time.monotonic()

    def write(self, positions, weight):
        # Match official arm SDK weight slot. Never publish to rt/lowcmd.
        for i in JOINTS:
            motor = self.cmd.motor_cmd[i]
            motor.mode = 1
            motor.q = positions[i]; motor.dq = 0.; motor.tau = 0.
            motor.kp = 40.; motor.kd = 1.5
        self.cmd.motor_cmd[29].q = weight
        self.cmd.crc = self.crc.Crc(self.cmd)
        self.publisher.Write(self.cmd)
        self.last_q, self.weight = dict(positions), weight

    def segment(self, initial, target, duration, weight_start=1., weight_end=1.):
        start = time.monotonic()
        while True:
            self.check_mode()
            joints = self.feedback()  # re-check after possibly blocking mode RPC
            t = min(1., (time.monotonic()-start)/duration)
            positions = {i:smooth(initial[i],target[i],t) for i in JOINTS}
            if self.last_q and abs(joints[WAIST][0]-self.last_q[WAIST]) > math.radians(8):
                raise RuntimeError('waist tracking error exceeds 8 degrees')
            self.write(positions,smooth(weight_start,weight_end,t))
            if t >= 1.: return
            time.sleep(.02)

    def run(self, angle, hold):
        validate(angle,hold)
        deadline = time.monotonic()+5
        while self.sample is None and time.monotonic()<deadline: time.sleep(.05)
        self.check_mode(); joints = self.feedback()
        if any(abs(v[1]) > .1 for v in joints.values()):
            raise RuntimeError('wait for waist and arms to be stationary')
        initial = {i:joints[i][0] for i in JOINTS}
        target = dict(initial); target[WAIST] += math.radians(angle)
        if abs(target[WAIST]) > math.radians(20):
            raise RuntimeError('absolute waist target exceeds conservative +/-20 degree bound')
        print('Start %.2f deg -> target %.2f deg; BOTH arms held; returns to start.' %
              (math.degrees(initial[WAIST]),math.degrees(target[WAIST])))
        input('With robot supervisor ready and arm_sdk exclusively available, press Enter: ')
        # Revalidate after human pause; do not command a stale captured posture.
        self.last_mode_check = -float('inf'); self.check_mode(); current = self.feedback()
        if any(abs(current[i][0]-initial[i]) > math.radians(2) for i in JOINTS):
            raise RuntimeError('posture changed during confirmation; run again')
        try:
            self.segment(initial,initial,2.,0.,1.)
            duration = max(3., 1.5*abs(angle)/5.)
            self.segment(initial,target,duration)
            self.segment(target,target,max(.05,hold))
            if abs(self.feedback()[WAIST][0]-target[WAIST]) > math.radians(3):
                raise RuntimeError('target was not reached within 3 degrees')
            self.segment(target,initial,duration)
        finally:
            if self.weight > 0 and self.last_q:
                # On abort, never force a return trajectory from unknown feedback.
                # Fade shared ownership using last commanded posture. Firmware
                # takeover is not a physical stop confirmation; supervisor required.
                positions = dict(self.last_q); weight = self.weight
                for step in range(51):
                    self.write(positions, weight*(1-step/50.))
                    time.sleep(.02)
                print('arm_sdk weight released; verify posture on the robot.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', required=True)
    parser.add_argument('--angle', type=float, required=True, help='relative degrees, positive left')
    parser.add_argument('--hold', type=float, default=1.)
    args = parser.parse_args()
    validate(args.angle,args.hold)
    WaistYaw(args.interface).run(args.angle,args.hold)


if __name__ == '__main__': main()
