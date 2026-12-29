"""Real G1_23 model/solver tests. Needs the pinned CasADi-capable ABI.

Calibration is deliberately synthetic and cannot be used for physical acceptance.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pytest

pytest.importorskip('casadi', reason='G1 requires CasADi 3.8.1')
pytest.importorskip('pinocchio.casadi', reason='G1 requires CasADi-enabled Pinocchio 4.1.0')
DRIVER=Path(__file__).resolve().parents[1]
if __name__ == '__main__':
    sys.path.insert(0, str(DRIVER.parent.parent))  # common.motion in a source checkout
sys.path.insert(0,str(DRIVER))
from motion.kinematics import IK
from motion.worker import NumericalWorker


def profile(tmp_path):
    root=DRIVER/'motion'
    p=json.loads((DRIVER/'tests/fixtures/calibration.json').read_text())
    p['urdf_path']=str(root/'models/body23.urdf')
    assert hashlib.sha256(Path(p['urdf_path']).read_bytes()).hexdigest()==p['urdf_sha256']
    p['version']='SYNTHETIC-NOT-ACCEPTED'
    p['locked_joints']=dict.fromkeys(p['locked_joints'],0.)
    for side in ('left','right'):
        p['palm_frames'][side]={'position':[.2,0.,0.],'orientation':[0.,0.,0.,1.]}
    path=tmp_path/'g1.json';path.write_text(json.dumps(p));return path


def test_real_solver_retains_five_dof_objective_and_complete_q(tmp_path):
    solver=IK(profile(tmp_path))
    assert solver.model.nq==10 and not solver.ik._strict_position
    q=np.zeros(10);solver.self_test(q)
    desired=q.copy();desired[3]=.2
    result=np.asarray(solver.solve(solver.palms(desired),q,q,deadline_monotonic=time.monotonic()+.3))
    assert result.shape==(10,) and np.max(np.abs(result))>.02
    assert len(solver.last_envelope['lower'])==10 and len(solver.residual)==2


def test_backend_check_cannot_mark_ik_ready_or_hide_a_failed_solve(tmp_path, monkeypatch):
    solver = IK(profile(tmp_path))
    q = np.zeros(10)

    def fail_load(*args):
        raise RuntimeError('backend unavailable')

    with monkeypatch.context() as patch:
        patch.setattr(solver.ik._casadi, 'nlpsol', fail_load)
        with pytest.raises(RuntimeError, match='backend unavailable'):
            solver.self_test(q)
    assert not solver.ik.ready()
    assert not solver.ik._backend_checked

    def fail_actual_solve(*args):
        raise ValueError('ik_not_converged')

    monkeypatch.setattr(solver.ik, 'solve', fail_actual_solve)
    with pytest.raises(ValueError, match='ik_not_converged'):
        solver.self_test(q)
    assert solver.ik._backend_checked
    assert not solver.ik.ready()
    assert solver.ik.snapshot()['history_depth'] == 0


def test_real_g1_process_has_only_ten_joint_result_and_two_eef(tmp_path):
    from scipy.spatial.transform import Rotation
    path=profile(tmp_path);reference=IK(path)
    worker=NumericalWorker(path,1.)
    try:
        assert worker.python_executable == sys.executable
        assert worker._process.args[0] == sys.executable
        q=[0.]*10;worker.self_test(q)
        now=time.monotonic_ns()
        body={'boot_id':'test','session_id':'test','seq':1,'source_seq':1,'mapping_epoch':1,
            'model_version':worker.profile['urdf_sha256'],'calibration_version':worker.profile_sha256,
            'frame':worker.profile['torso_frame'],'valid_until_ns':now+300_000_000,
            'values':[v for t in reference.palms(q) for v in t[:3,3].tolist()+Rotation.from_matrix(t[:3,:3]).as_quat().tolist()]}
        state={'state':'ready','feedback':{'q':q,'dq':q,'arm_ns':now},'commanded_q':q}
        assert len(worker.solve_frame(body,state,1))==10
        state['feedback']['arm_ns']=time.monotonic_ns()
        rendered = worker.render(state,{'state':'active'},False,1)
        assert len(rendered['poses'])==2
        display = rendered['visualization']
        assert 'body' not in display and len(display['torso']) == 3
        assert all(len(point) == 3 for line in display['torso'] for point in line)
        np.testing.assert_allclose(display['torso'][0][0], display['measured'][0][0])
        np.testing.assert_allclose(display['torso'][0][3], display['measured'][1][0])
    finally:worker.close()


def test_card_configures_empty_arm_and_keeps_previous_on_invalid_candidate(tmp_path):
    from arm_stream import ArmStreamExecutor
    from motion_control import MotionControl
    path = profile(tmp_path)
    # Synthetic feedback; no channel or SDK is constructed and no start is called.
    executor = ArmStreamExecutor({}, 'g1', None, snapshot=lambda: {
        'q': [0.]*10, 'dq': [0.]*10, 'arm_ns': time.monotonic_ns(),
        'fault': False, 'model_verified': True})
    card = MotionControl({}, executor)
    try:
        result = card.dispatch('config', {'calibration_path': str(path), 'joint_velocity_rad_s': 1.})
        assert result.get('state') == 'configured', result
        assert result['config']['calibration_path'] == str(path)
        assert result['effector_ids'] == ['left', 'right']
        assert executor.profile_sha256 == card.solver.profile_sha256
        previous, digest = card.solver, executor.profile_sha256
        invalid = tmp_path/'invalid.json'
        data = json.loads(path.read_text()); data['urdf_sha256'] = 'invalid'
        invalid.write_text(json.dumps(data))
        rejected = card.dispatch('config', {'calibration_path': str(invalid)})
        assert rejected['state'] == 'error'
        assert executor.profile_sha256 == digest and card.solver is previous
        assert card.cfg['calibration_path'] == str(path)
        assert executor.session_id is None and executor._thread is None
    finally:
        card.stop()


def test_rejected_joint_envelope_cannot_contaminate_next_valid_target(tmp_path, monkeypatch):
    solver=IK(profile(tmp_path))
    q=np.zeros(10)
    assert solver.self_test(q)['ready']
    assert solver.ik.snapshot()['history_depth']==0
    targets=solver.palms(q)
    envelope=solver.motion_envelope
    def reject(*args, **kwargs):
        raise ValueError('motion_envelope_joint_limit')
    monkeypatch.setattr(solver, 'motion_envelope', reject)
    for _ in range(4):
        with pytest.raises(ValueError,match='motion_envelope_joint_limit'):
            solver.solve(targets,q,q,deadline_monotonic=time.monotonic()+1.)
        assert solver.ik.snapshot()['history_depth']==0
    monkeypatch.setattr(solver, 'motion_envelope', envelope)
    assert len(solver.solve(targets,q,q,deadline_monotonic=time.monotonic()+1.))==10
    assert solver.ik.snapshot()['history_depth']==1


def test_inward_targets_remain_valid_and_joint_limits_are_enforced(tmp_path):
    # IPOPT accounts process CPU. Like NumericalWorker, keep unrelated pytest
    # threads out of the solver process. No retry or change to the 65 ms cap.
    result = subprocess.run([sys.executable, str(Path(__file__).resolve()), str(tmp_path)],
                            capture_output=True, text=True, errors='replace', timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'inward and joint limit checks passed' in result.stdout.splitlines()


def _check_inward_targets(tmp_path):
    solver=IK(profile(tmp_path))
    q=np.array([.2037558,.28927523,.05398893,1.03511345,-.07312774,
                .22553113,-.3246167,.02247042,.80643052,.08557935])
    # Mirror worker startup before the timed solve. The self-test performs
    # a real zero-motion solve and resets history; no solve is retried.
    assert solver.self_test(q)['ready']
    assert solver.ik.snapshot()['history_depth']==0
    targets=[t.copy() for t in solver.palms(q)]
    targets[0][1,3]-=.3;targets[1][1,3]+=.3
    assert len(solver.solve(targets,q,q,deadline_monotonic=time.monotonic()+1))==10
    invalid=q.copy();invalid[0]=100.
    with pytest.raises(ValueError,match='joint_limit'):
        solver.motion_envelope(q,q,invalid)


def test_packaged_geometry_matches_existing_solver_with_same_measured_posture(tmp_path):
    from motion.profile import session_profile
    path, directory = session_profile(DRIVER/'motion/body23_fixed_hand.json',
        {'arm_ns': 1_000_000_000, 'locked_joints': dict.fromkeys(
            json.loads((DRIVER/'motion/body23_fixed_hand.json').read_text())['locked_joint_names'], 0.)},
        1_000_000_000)
    try:
        current, previous = IK(path), IK(profile(tmp_path))
        q = np.zeros(10)
        current.self_test(q); previous.self_test(q)
        for joint, offset in ((0,.1),(1,.1),(3,.2),(6,-.1),(8,.2)):
            target = q.copy(); target[joint] = offset
            poses = previous.palms(target)
            before = previous.solve(poses, q, q, deadline_monotonic=time.monotonic()+1.)
            after = current.solve(poses, q, q, deadline_monotonic=time.monotonic()+1.)
            assert np.allclose(after, before, atol=1e-9, rtol=0)
    finally:
        directory.cleanup()


def test_default_profile_real_worker_lifetime_and_no_hardware(tmp_path):
    from types import SimpleNamespace
    from arm_stream import ArmStreamExecutor, LOCKED_NAMES
    from motion_control import MotionControl
    config = {'calibration_path': str(DRIVER/'motion/body23_fixed_hand.json'),
              'servo_position': True, 'joint_velocity_rad_s': 1.}
    baseline = {'waist': .01}
    def feedback():
        joints = dict.fromkeys(LOCKED_NAMES, 0.)
        joints['waist_yaw_joint'] = baseline['waist']
        return {'q': [0.]*10, 'dq': [0.]*10, 'arm_ns': time.monotonic_ns(), 'locked_joints': joints}
    arm = ArmStreamExecutor(config, 'offline', SimpleNamespace(), snapshot=feedback)
    motion = MotionControl(dict(config), arm)
    try:
        assert motion.calibrate()['calibrated']
        first = Path(motion.solver.path)
        assert first.is_file() and motion.solver.profile['locked_joints']['waist_yaw_joint'] == .01
        assert arm._channel is None and arm.session_id is None
        baseline['waist'] = -.02
        assert motion.calibrate()['calibrated']
        assert not first.exists()
        second = Path(motion.solver.path)
        assert second.is_file() and motion.solver.profile['locked_joints']['waist_yaw_joint'] == -.02
        assert arm._channel is None and arm.session_id is None
    finally:
        motion.stop()
    assert not second.exists()


def test_real_alignment_and_joint_replay_envelope_without_hardware(tmp_path):
    from types import SimpleNamespace
    from motion.visualization import snapshot
    solver = IK(profile(tmp_path))
    q = [0.]*10
    solver.self_test(q)
    solver.solve(solver.palms(q), q, q)
    state = {'feedback': {'q': q, 'dq': q, 'arm_ns': time.monotonic_ns()}, 'state': 'ready'}
    display = snapshot(SimpleNamespace(solver=solver, link=SimpleNamespace(feedback=lambda: state),
                                       output={}, hardware_output=False))
    assert display['alignment']['ready']
    assert display['alignment']['error_reference'] == 'ik'
    assert display['alignment']['left']['position_error_m'] <= .03
    state['feedback']['arm_ns'] -= 200_000_000
    assert snapshot(SimpleNamespace(solver=solver, link=SimpleNamespace(feedback=lambda: state),
                                   output={}, hardware_output=False))['alignment']['state'] == 'unavailable'
    worker = NumericalWorker(profile(tmp_path), 1.)
    try:
        proof = worker.joint_envelope(q, q, [.01]*10)
        assert all(lo <= .01 <= hi for lo, hi in zip(proof['lower'], proof['upper']))
        with pytest.raises(ValueError, match='joint_limit'):
            worker.joint_envelope(q, q, [100.]*10)
    finally:
        worker.close()


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('IK regression requires assertions')
    _check_inward_targets(Path(sys.argv[1]))
    print('inward and joint limit checks passed')
