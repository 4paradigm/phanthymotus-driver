"""Offline actuator/state-machine evidence, with explicit SDK/plant substitutes.

Synthetic calibration is never evidence for robot acceptance. No start() or
ChannelFactory call is made; the actual protocol, envelope, limiter and release
state machine run with a deterministic clock.
"""
import hashlib
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest

DRIVER=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(DRIVER))
from arm_stream import ArmStreamExecutor, GravityCompensation, JOINT_NAMES, MOTOR_IDS
from common.motion.protocol import envelope


class Channel:
    def __init__(self):self.writes=[];self.closed=False;self.success=True
    def publish_stream(self,q,tau,*,weight):
        if not self.success:return False
        self.writes.append((list(q),None if tau is None else list(tau),weight));return True
    def close(self):self.closed=True


def calibration(tmp_path):
    data=json.loads((DRIVER/'tests/fixtures/calibration.json').read_text())
    data['urdf_path']=str(DRIVER/'motion/models/body23.urdf')
    data['locked_joints']=dict.fromkeys(data['locked_joints'],0.)
    path=tmp_path/'synthetic.json';path.write_text(json.dumps(data));return path


def rig(tmp_path,*,gravity=None,client=None,claim=True,servo=False):
    now=[1_000_000_000];q=[0.]*10
    sample={'q':q,'dq':[0.]*10,'arm_ns':now[0],'fault':False,'model_verified':True}
    channel=Channel();gravity_calls=[];sdk=[]
    def compensate(values):gravity_calls.append(list(values));return [x+.1 for x in values]
    arm=ArmStreamExecutor({'live_enabled':True,'servo_position':servo},'g1',client or SimpleNamespace(ExecuteAction=lambda x:sdk.append(x) or 0),
        snapshot=lambda:sample,channel=channel,gravity=gravity or compensate,clock=lambda:now[0])
    arm.configure_profile(calibration(tmp_path));arm._prepared=True
    if claim:assert arm.dispatch('claim',{})['state']=='ready'
    def advance(ms,*,fresh=True,follow=True):
        now[0]+=int(ms*1e6)
        if fresh:sample['arm_ns']=now[0]
        if follow and channel.writes:sample['q']=channel.writes[-1][0][:]
    return arm,sample,channel,advance,gravity_calls,sdk


def packet(arm,seq=1,*,target=.5,width=1.,life=300,changes=None):
    now=arm.clock()
    body=envelope(dict(boot_id=arm.boot_id,session_id=arm.session_id,secret=arm.secret),
        seq=seq,source_seq=seq,mapping_epoch=1,generated_ns=now,valid_until_ns=now+life*1_000_000,
        mode='joint_position',dof=10,values=[target]*10,**arm.versions)
    record={k:body[k] for k in ('boot_id','session_id','seq','source_seq','mapping_epoch','model_version',
        'calibration_version','frame','valid_until_ns')}
    record.update(schema='motus.motion.envelope/1',measured_ns=now,lower=[-width]*10,upper=[width]*10)
    record.update(changes or {})
    arm.install_motion_envelope(record)
    return body


def test_twenty_hz_inputs_execute_continuously_at_one_rad_per_second(tmp_path):
    arm,s,ch,advance,gravity,_=rig(tmp_path)
    for seq in range(10):
        assert arm.accept_control(packet(arm,seq))
        for _ in range(5):advance(10);arm.tick()
    assert len(ch.writes)==50
    assert ch.writes[-1][0]==pytest.approx([.5]*10)
    assert all(b[0][0]-a[0][0]<=.010000001 for a,b in zip(ch.writes,ch.writes[1:]))
    assert gravity==[w[0] for w in ch.writes]
    assert ch.writes[-1][1]==pytest.approx([.6]*10)
    assert ch.writes[-1][2]==pytest.approx(.25)
    advance(251);arm.tick()
    assert arm.state=='hold' and arm.latest is None and ch.writes[-1][1] is None


def test_clock_delay_cannot_accumulate_motion_and_old_packets_cannot_resume(tmp_path):
    arm,_,ch,advance,_,_=rig(tmp_path)
    old=packet(arm);arm.accept_control(old)
    advance(200);arm.tick();assert ch.writes[-1][0]==pytest.approx([.02]*10)
    advance(101);arm.tick();advance(10);arm.tick()
    assert arm.status()['continuation_ready']
    session=arm.session_id
    advance(2000)
    with pytest.raises(ValueError):arm.accept_control(old)
    arm.accept_control(packet(arm,2));arm.tick()
    assert arm.session_id==session and ch.writes[-1][0]==pytest.approx([.04]*10)


def test_nearby_proof_does_not_authorize_complete_endpoint(tmp_path):
    arm,_,ch,advance,_,_=rig(tmp_path)
    arm.accept_control(packet(arm,width=.025));advance(20);arm.tick()
    advance(20);arm.tick()
    assert arm.reason=='motion_envelope_exceeded' and len(ch.writes)==1
    advance(10);arm.tick();advance(10);arm.tick()
    assert arm.status()['continuation_ready']
    arm.accept_control(packet(arm,2));advance(20);arm.tick()
    assert arm.state=='active'


@pytest.mark.parametrize('changes',[{'seq':99},{'mapping_epoch':2},{'calibration_version':'bad'},{'model_version':'bad'},
                                    {'frame':'bad'},{'source_seq':8}])
def test_proof_identity_mismatch_never_writes(tmp_path,changes):
    arm,_,ch,_,_,_=rig(tmp_path)
    with pytest.raises(ValueError,match='motion_envelope'):arm.accept_control(packet(arm,changes=changes))
    assert not ch.writes


@pytest.mark.parametrize('failure',['gravity','torque','sdk'])
def test_compensation_or_sdk_failure_is_not_zero_torque_or_success(tmp_path,failure):
    arm,_,ch,advance,_,_=rig(tmp_path)
    if failure=='gravity':arm._gravity=lambda _:(_ for _ in ()).throw(RuntimeError('model_failed'))
    if failure=='torque':arm._gravity=lambda _:[999.]*10
    if failure=='sdk':ch.success=False
    arm.accept_control(packet(arm));advance(10);arm.tick()
    assert arm.state=='fault' and arm.applied_seq==-1 and not ch.writes
    assert arm.first_fault and arm.latest is None


def test_transient_feedback_loss_holds_then_fresh_frame_can_resume_without_restart(tmp_path):
    arm,s,ch,advance,_,_=rig(tmp_path)
    arm.accept_control(packet(arm));advance(10);arm.tick()
    advance(201,fresh=False);arm.tick();assert arm.state=='hold' and len(ch.writes)==1
    advance(10);arm.tick();advance(10);arm.tick()
    assert arm.status()['continuation_ready']
    arm.accept_control(packet(arm,2));advance(10);arm.tick();assert arm.state=='active'
    s['error']='invalid_sample';advance(10);arm.tick();assert arm.state=='fault'
    s.pop('error');advance(10);arm.tick();assert arm.state=='fault'


def progress_release(arm,advance,until):
    for _ in range(300):
        advance(10);arm.tick()
        if arm._rpc_thread:arm._rpc_thread.join(.05)
        if arm._operation['state']==until:return
    pytest.fail(str(arm._operation))


def test_release_requires_real_zero_weight_writes_then_new_measured_confirmation(tmp_path):
    arm,s,ch,advance,_,sdk=rig(tmp_path)
    arm.accept_control(packet(arm));advance(10);arm.tick()
    credentials={'session_id':arm.session_id,'secret':arm.secret}
    args={**credentials,'operation_id':'release-one'}
    first=arm.dispatch('release',args)
    assert first['state']=='holding' and not first['return_completed']
    assert arm.dispatch('release',args)==first
    with pytest.raises(ValueError):arm.accept_control(packet(arm,2))
    progress_release(arm,advance,'awaiting_feedback')
    op=arm.dispatch('finish_status',{'operation_id':'release-one'})
    assert sdk==[99] and op['zero_writes']==5 and op['handback_confirmed']
    assert op['sdk_return']==0 and not op['physical_confirmed'] and arm.session_id
    stamp=s['arm_ns'];advance(10,fresh=False);arm.tick();assert not arm._operation['physical_confirmed']
    progress_release(arm,advance,'completed')
    assert s['arm_ns']>stamp and ch.closed and arm.session_id is None
    final=arm.dispatch('release',{'operation_id':'release-one'})
    assert final['physical_confirmed'] and final['return_completed'] and sdk==[99]
    assert arm.dispatch('release',args)==final  # Retry may carry the retired lease.
    assert arm.stop()['authority_released'] and arm._closed.is_set()


def test_unknown_sdk_receipt_never_retries_implicitly(tmp_path):
    invoked=[]
    def fail(action):invoked.append(action);raise TimeoutError('unknown_sdk')
    arm,_,_,advance,_,_=rig(tmp_path,client=SimpleNamespace(ExecuteAction=fail))
    arm.dispatch('release',{'operation_id':'one'});progress_release(arm,advance,'unknown')
    assert arm.dispatch('release',{'operation_id':'two'})['code']=='release_result_unknown'
    assert arm.dispatch('release',{'operation_id':'one'})['state']=='unknown'
    assert invoked==[99]
    assert arm.status()['ownership_held']
    with pytest.raises(ValueError,match='motion_owned_by_teleop'):
        with arm.legacy():pass
    assert arm.dispatch('release',{'operation_id':'two','retry':True})['state']=='holding'


def test_stop_cancels_pending_99_but_still_completes_safe_sdk_handback(tmp_path):
    arm,_,_,advance,_,sdk=rig(tmp_path)
    arm.dispatch('release',{'operation_id':'cancel-me'});advance(10);arm.tick()
    stopped=arm.dispatch('stop',{})
    assert stopped['cancel_requested'] and stopped['action_id'] is None
    progress_release(arm,advance,'completed')
    assert sdk==[] and arm._operation['handback_confirmed'] and arm.session_id is None


def test_repeated_stop_waits_for_same_vendor_receipt_and_fresh_rest(tmp_path):
    arm,_,_,advance,_,sdk=rig(tmp_path)
    arm.dispatch('release',{'operation_id':'already-sent'})
    progress_release(arm,advance,'awaiting_feedback')
    stopped=arm.dispatch('stop',{})
    assert sdk==[99] and stopped['state']=='awaiting_feedback'
    assert stopped['stop_pending_vendor_action'] and stopped['operation_id']=='already-sent'
    assert arm.session_id and not stopped['physical_confirmed']
    assert arm.dispatch('stop',{})['operation_id']=='already-sent'
    advance(10,fresh=False);arm.tick()
    assert arm.status()['ownership_held']
    progress_release(arm,advance,'completed')
    assert arm._operation['physical_confirmed'] and not arm.status()['ownership_held']
    assert sdk==[99]


def test_sdk_3104_and_repeated_stops_keep_ownership_without_retry(tmp_path):
    invoked=[]
    def timeout(action):invoked.append(action);return 3104
    arm,_,_,advance,_,_=rig(tmp_path,client=SimpleNamespace(ExecuteAction=timeout))
    arm.dispatch('release',{'operation_id':'sdk-timeout'})
    progress_release(arm,advance,'unknown')
    assert arm._operation['reason']=='release_sdk_timeout'
    for _ in range(3):
        assert arm.dispatch('stop',{})['code']=='release_result_unknown'
        advance(200);arm.tick()
    assert invoked==[99] and arm.status()['ownership_held']
    assert not arm._operation['physical_confirmed']


def test_legacy_rpc_return_does_not_release_ownership_and_stop_uses_99(tmp_path):
    arm,_,ch,advance,_,sdk=rig(tmp_path,claim=False)
    arm._channel_open=False
    with arm.legacy():pass
    assert arm.dispatch('claim',{})['code']=='legacy_motion_pending'
    result=arm.dispatch('stop',{'operation_id':'legacy-stop'})
    assert result['action_id']==99
    progress_release(arm,advance,'awaiting_feedback')
    assert sdk==[99] and arm._operation['zero_writes']==0 and not ch.writes
    assert arm._legacy_pending
    progress_release(arm,advance,'completed');assert not arm._legacy_pending


def test_release_rpc_timeout_does_not_block_stop_or_issue_second_rpc(tmp_path):
    entered,finish=threading.Event(),threading.Event()
    invoked=[]
    def blocked(action):invoked.append(action);entered.set();finish.wait(2);return 0
    arm,s,_,advance,_,_=rig(tmp_path,client=SimpleNamespace(ExecuteAction=blocked),claim=False)
    arm._channel_open=False
    arm.dispatch('release',{'operation_id':'blocked'});advance(10);arm.tick()
    assert entered.wait(.5)
    try:
        advance(10001);arm.tick()
        assert arm._operation['state']=='unknown'
        assert arm.dispatch('stop',{})['code']=='release_result_unknown'
    finally:finish.set();arm._rpc_thread.join(.5)
    assert arm._operation['state']=='awaiting_feedback' and arm.status()['ownership_held']
    advance(10,fresh=False);arm.tick()
    assert not arm._operation['physical_confirmed']
    s['dq']=[.1]*10
    advance(150);arm.tick()
    assert arm.status()['ownership_held']
    s['dq']=[0.]*10
    progress_release(arm,advance,'completed')
    assert invoked==[99] and arm._operation['physical_confirmed']
    assert not arm.status()['ownership_held']


def test_management_retry_and_lost_resume_reply_cancel_exact_new_lease(tmp_path):
    arm,_,_,advance,_,_=rig(tmp_path,claim=False)
    request={'request_id':'a'*32,'request_valid_until_ns':arm.clock()+300_000_000}
    result=arm.dispatch('claim',request)
    assert arm.dispatch('claim',request)==result
    arm.dispatch('pause',result);advance(10);arm.tick();advance(10);arm.tick()
    request={**result,'request_id':'b'*32,'request_valid_until_ns':arm.clock()+300_000_000}
    resumed=arm.dispatch('resume',request)
    assert resumed['session_id']!=result['session_id'] and arm.dispatch('resume',request)==resumed
    cancelled=arm.dispatch('release',request)
    assert cancelled['state']=='holding' and arm.release_requested
    assert arm.dispatch('resume',request)['code']=='management_cancelled'


def test_configuration_digest_rejection_preserves_previous_model(tmp_path):
    arm,_,_,_,_,_=rig(tmp_path,claim=False)
    previous=(arm.profile,arm.profile_sha256,arm._gravity)
    with pytest.raises(ValueError,match='executor_calibration_mismatch'):
        arm.configure_profile(calibration(tmp_path),expected_sha256='0'*64)
    assert (arm.profile,arm.profile_sha256,arm._gravity)==previous


def test_arm_start_checks_actual_topic_and_joint_descriptor_before_start(tmp_path):
    from motion_control import MotionControl
    arm,_,_,_,_,_=rig(tmp_path,claim=False)
    card=MotionControl({},arm)
    card.solver=SimpleNamespace(profile=arm.profile,profile_sha256=arm.profile_sha256,
        lower=[p[0] for p in arm.limits],upper=[p[1] for p in arm.limits],velocity=arm.velocity)
    arm.motion_control=card
    starts=[];arm.start=lambda:starts.append(True)
    descriptor=card.control_interface('joint_position')
    assert arm.dispatch('start',{'input_topic':'/g1/motion/control/command'})['code']=='arm_input_topic_mismatch'
    assert arm.dispatch('start',{'control_interface':card.control_interface('eef_pose')})['code']=='invalid_control_descriptor'
    wrong={**descriptor,'dof':14}
    assert arm.dispatch('start',{'control_interfaces':{'joints':wrong}})['code']=='invalid_control_descriptor'
    assert not starts
    assert arm.dispatch('start',{'input_topic':'/g1/motion/arm/command',
        'control_interface':descriptor,'control_interfaces':{'joints':descriptor}})['state']=='ready'
    assert starts==[True]


def test_actual_rnea_is_ten_joint_nonzero_gravity_and_no_ik(tmp_path):
    pytest.importorskip('pinocchio')
    path=calibration(tmp_path);p=json.loads(path.read_text())
    model=GravityCompensation(p,p['urdf_path'])
    result=model([.2]*10)
    assert model.model.nq==10 and tuple(model.model.names)[1:]==JOINT_NAMES
    assert len(result)==10 and max(map(abs,result))>.1


def test_actual_sdk_stream_writes_only_ten_selected_joints_and_checks_receipt():
    from arm_sdk import ArmSdkChannel,WEIGHT_MOTOR_ID
    channel=ArmSdkChannel(grippers=False,waist=False,driven_arm_ids=MOTOR_IDS)
    message=SimpleNamespace(motor_cmd=[SimpleNamespace(q=0.,dq=0.,tau=0.) for _ in range(35)],crc=0)
    written=[];publisher=SimpleNamespace(Write=lambda m:written.append(m) or True,Close=lambda:None)
    channel._arm_pub=publisher;channel._message=message
    assert channel.publish_stream([.2]*10,[.3]*10,weight=.4)
    assert [message.motor_cmd[i].tau for i in MOTOR_IDS]==[.3]*10
    assert all(message.motor_cmd[i].mode==1 for i in MOTOR_IDS)
    assert all((message.motor_cmd[i].kp,message.motor_cmd[i].kd)==((40.,1.5) if i in (19,26) else (80.,3.)) for i in MOTOR_IDS)
    assert message.motor_cmd[WEIGHT_MOTOR_ID].q==.4
    assert all(message.motor_cmd[i].q==0 for i in set(range(35))-set(MOTOR_IDS)-{WEIGHT_MOTOR_ID})
    # An unacknowledged command must not leak torque or weight into handback.
    for failure in (False, RuntimeError('DDS write_failed')):
        def fail(_):
            if isinstance(failure, Exception):
                raise failure
            return failure
        publisher.Write = fail
        with pytest.raises(RuntimeError, match='write_failed'):
            channel.publish_stream([.4]*10, [.5]*10, weight=.8)
        assert channel._last_target == [.2]*10 and channel.weight == .4
        assert all(message.motor_cmd[i].q == .2 for i in MOTOR_IDS)
        publisher.Write = lambda _: True
        assert channel.publish_stream(channel._last_target, None, weight=.4)
        assert all(message.motor_cmd[i].tau == .3 for i in MOTOR_IDS)


def test_prepare_requires_fresh_feedback_without_hardware_writes(tmp_path):
    arm, sample, channel, advance, _, _ = rig(tmp_path, claim=False, servo=True)
    arm._prepared = False
    assert arm.dispatch('prepare_operator_session', {}) == {'state': 'ready', 'prepared': True}
    assert not channel.writes and arm.session_id is None
    arm._prepared = False
    advance(201, fresh=False)
    assert arm.dispatch('prepare_operator_session', {})['code'] == 'arm_feedback_stale'
    assert not arm._prepared and not channel.writes


def test_prepare_rejects_disabled_live(tmp_path):
    arm, _, channel, _, _, _ = rig(tmp_path, claim=False, servo=True)
    arm._prepared = False
    arm.cfg['live_enabled'] = False
    assert arm.dispatch('prepare_operator_session', {})['code'] == 'live_disabled'
    assert not arm._prepared and not channel.writes


def test_raw_motor_telemetry_does_not_gate_arm_but_invalid_sample_does(tmp_path):
    arm, _, *_ = rig(tmp_path, claim=False)
    arm._snapshot_provider = None
    arm._fsm = {'arm_ns':arm.clock(), 'fsm_id':801}
    arm.profile['safety']['allowed_fsm_ids']=[500,801]
    low,high=arm.profile['safety']['voltage_range']
    motors=[SimpleNamespace(q=0.,dq=0.,mode=0,motorstate=0,
        vol=(low+high)/2,temperature=[20,20]) for _ in range(29)]
    for i in MOTOR_IDS: motors[i].mode=1
    motors[10].q=.02009
    motors[12].q=-.02193
    msg=SimpleNamespace(tick=1,motor_state=motors,wireless_remote=[0]*40,mode_machine=4)
    arm._on_state(msg)
    epoch=arm.feedback_epoch
    msg.tick=2;arm._on_state(msg)
    assert arm.feedback_epoch==epoch
    arm._feedback['arm_ns']-=101_000_000
    msg.tick=3;arm._on_state(msg)
    assert arm.feedback_epoch==epoch+1
    state,_,_=arm._fresh()
    assert 'fault' not in state
    assert state['motor_telemetry'][0]['motorstate']==0
    motors[15].motorstate=5;msg.tick=4;arm._on_state(msg)
    assert arm._fresh()[0]['motor_telemetry'][0]['motorstate']==5
    motors[15].mode=0;motors[15].vol=0;motors[15].temperature=[150,150]
    msg.tick=5;arm._on_state(msg)
    assert arm._fresh()[0]['motor_telemetry'][0]['temperature']==[150,150]
    epoch=arm.feedback_epoch
    msg.tick=6;msg.motor_state=[];arm._on_state(msg)
    assert arm.feedback_epoch==epoch+1  # fenced at the bad sample itself
    with pytest.raises(ValueError,match='arm_feedback_invalid'): arm._fresh()


def test_normal_arm_substate_changes_preserve_authorization_epoch(tmp_path):
    arm, _, _, advance, _, _ = rig(tmp_path, claim=False)
    arm._on_fsm(SimpleNamespace(fsm_id=801, fsm_mode=0))
    epoch = arm.feedback_epoch
    for mode in (3, 0, 3):
        advance(10)
        arm._on_fsm(SimpleNamespace(fsm_id=801, fsm_mode=mode))
        assert arm.feedback_epoch == epoch
        assert arm._fsm['fsm_mode'] == mode
    advance(101)
    arm._on_fsm(SimpleNamespace(fsm_id=801, fsm_mode=0))
    assert arm.feedback_epoch == epoch + 1


@pytest.mark.parametrize('before,after', [
    ((801, 0), (801, 1)), ((801, 3), (500, 3)),
    ((500, 0), (500, 3)), ((801, 1), (801, 0)),
])
def test_other_fsm_changes_revoke_authorization_epoch(tmp_path, before, after):
    arm, *_ = rig(tmp_path, claim=False)
    arm._on_fsm(SimpleNamespace(fsm_id=before[0], fsm_mode=before[1]))
    epoch = arm.feedback_epoch
    arm._on_fsm(SimpleNamespace(fsm_id=after[0], fsm_mode=after[1]))
    assert arm.feedback_epoch == epoch + 1


def test_duplicate_stop_while_confirming_handback_does_not_invent_vendor_action(tmp_path):
    arm,_,ch,advance,_,sdk=rig(tmp_path)
    arm.dispatch('stop',{})
    progress_release(arm,advance,'confirming_handback')
    ident=arm._operation['operation_id']
    for _ in range(3):
        result=arm.dispatch('stop',{})
        assert result['state']=='confirming_handback' and result['operation_id']==ident
    progress_release(arm,advance,'completed')
    assert not sdk and not arm.status()['ownership_held']


def test_plain_stop_finishes_after_one_measured_handback_confirmation(tmp_path):
    arm,s,ch,advance,_,sdk=rig(tmp_path)
    arm.replay_deadline_ns=arm.clock()+100_000_000
    arm.dispatch('stop',{})
    assert arm.replay_deadline_ns is None
    progress_release(arm,advance,'confirming_handback')
    # A fresh 100 ms window at rest is required, including after velocity noise.
    s['dq']=[.03]*10
    for _ in range(20):advance(10);arm.tick()
    assert arm.status()['ownership_held'] and not ch.closed
    s['dq']=[0.]*10
    advance(10);arm.tick()
    advance(100);arm.tick()
    assert arm._operation['state']=='completed'
    assert arm._operation['physical_confirmed'] and ch.closed
    assert not arm.status()['ownership_held'] and not sdk


def test_timed_out_zero_weight_stop_accepts_late_fresh_rest_without_writes(tmp_path):
    arm,s,ch,advance,_,sdk=rig(tmp_path)
    arm.dispatch('stop',{})
    progress_release(arm,advance,'confirming_handback')
    s['dq']=[.03]*10
    advance(10001);arm.tick()
    assert arm._operation['state']=='unknown'
    assert arm._operation['timed_out_state']=='confirming_handback'
    writes=len(ch.writes)
    for _ in range(20):advance(10);arm.tick()
    assert arm.status()['ownership_held'] and len(ch.writes)==writes
    s['dq']=[0.]*10
    # Stale samples cannot clear ownership.
    advance(101,fresh=False);arm.tick()
    assert arm.status()['ownership_held']
    advance(10);arm.tick()
    advance(100);arm.tick()
    assert arm._operation['physical_confirmed'] and not arm.status()['ownership_held']
    assert len(ch.writes)==writes and not sdk


@pytest.mark.parametrize('change', [
    {'action_id':99}, {'request_sent':True}, {'zero_writes':4},
    {'reason':'release_sdk_error'}, {'timed_out_state':'handback'},
])
def test_late_rest_cannot_clear_unconfirmed_or_vendor_release(tmp_path,change):
    arm,s,ch,advance,_,sdk=rig(tmp_path)
    arm.dispatch('stop',{})
    progress_release(arm,advance,'confirming_handback')
    s['dq']=[.03]*10
    advance(10001);arm.tick()
    arm._operation.update(change)
    s['dq']=[0.]*10
    for _ in range(30):advance(10);arm.tick()
    assert arm.status()['ownership_held'] and not ch.closed and not sdk


def test_idle_stop_does_not_clear_unknown_prior_release(tmp_path):
    arm,_,_,_,_,_=rig(tmp_path,claim=False);arm._channel_open=False
    arm._operation={'state':'unknown'}
    result=arm.dispatch('stop',{})
    assert result['code']=='release_result_unknown' and arm.status()['ownership_held']


@pytest.mark.parametrize('servo', [False, True])
def test_servo_claim_starts_at_measured_position_despite_velocity_noise(tmp_path, servo):
    arm, sample, channel, _, _, _ = rig(tmp_path, claim=False, servo=servo)
    sample['q'] = [.1]*10
    sample['dq'] = [.035]*10
    channel.open = lambda: None
    result = arm.dispatch('claim', {})
    if servo:
        assert result['state'] == 'ready'
        assert arm.last_q == sample['q'] and arm._weight == 0
        assert not channel.writes
    else:
        assert result['code'] == 'robot_not_stopped'
        assert not arm.session_id


def low_state(tick, q=0.):
    return SimpleNamespace(tick=tick, motor_state=[SimpleNamespace(
        q=q, dq=0., mode=1, motorstate=0, vol=48., temperature=[20, 20]) for _ in range(29)])


def test_delayed_source_progress_cannot_refresh_feedback_or_start_reset(tmp_path):
    arm, _, ch, advance, _, sdk = rig(tmp_path, claim=False, servo=True)
    arm._snapshot_provider = None
    arm._fsm = {'arm_ns': arm.clock(), 'fsm_id': 500}
    arm._on_state(low_state(1000))
    first = arm._snapshot()['arm_ns']
    advance(20_000)
    arm._fsm['arm_ns'] = arm.clock()
    arm._on_state(low_state(1020, .3))
    assert arm._snapshot()['arm_ns'] == first + 20_000_000
    with pytest.raises(ValueError, match='arm_feedback_stale'):
        arm._fresh()
    assert arm.dispatch('operator_reset', {})['code'] == 'arm_feedback_stale'
    assert not ch.writes and not sdk
    arm._on_state(low_state(21000, .1))
    assert arm._fresh()[1] == [.1]*10


def test_feedback_callback_does_not_wait_for_motion_lock(tmp_path):
    arm, _, _, _, _, _ = rig(tmp_path, claim=False)
    arm._snapshot_provider = None
    finished = threading.Event()
    def receive():
        arm._on_state(low_state(1000))
        arm._on_fsm(SimpleNamespace(fsm_id=500, fsm_mode=0))
        finished.set()
    with arm.lock:
        thread = threading.Thread(target=receive)
        thread.start()
        completed_while_locked = finished.wait(.5)
    thread.join(1)
    assert completed_while_locked
    assert arm._fresh()[1] == [0.]*10


def test_source_tick_wrap_and_duplicates_preserve_sample_age(tmp_path):
    arm, _, _, advance, _, _ = rig(tmp_path, claim=False)
    arm._snapshot_provider = None
    arm._on_state(low_state(0xfffffff0))
    first = arm._snapshot()['arm_ns']
    advance(32)
    arm._on_state(low_state(16, .1))
    assert arm._snapshot()['arm_ns'] == first + 32_000_000
    advance(201)
    arm._on_state(low_state(16, .2))
    arm._on_state(low_state(15, .3))
    assert arm._snapshot()['q'] == [.1]*10
    with pytest.raises(ValueError, match='arm_feedback_stale'):
        arm._fresh()


def test_latest_feedback_real_dds_while_motion_lock_is_held():
    import subprocess
    result = subprocess.run([sys.executable, '-c',
        'from test_arm_stream import check_latest_feedback_dds; check_latest_feedback_dds()'],
        cwd=DRIVER/'tests', capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr


def check_latest_feedback_dds():
    import time
    import weakref
    from cyclonedds.qos import Policy
    from cyclonedds.sub import DataReader
    from unitree_sdk2py.core import channel as sdk_channel
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    sdk_channel.ChannelConfigHasInterface = '''<CycloneDDS><Domain><General>
      <Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast>
      </General><Discovery><Peers><Peer Address="127.0.0.1"/></Peers></Discovery>
      <Tracing><Verbosity>none</Verbosity></Tracing></Domain></CycloneDDS>'''
    sdk_channel.ChannelFactoryInitialize(97, 'lo')
    arm = ArmStreamExecutor({}, 'test', None)
    publisher = sdk_channel.ChannelPublisher('rt/lowstate', LowState_)
    publisher.Init()
    original_init = DataReader.__init__
    readers = []
    def track_reader(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        readers.append(weakref.ref(self))
    DataReader.__init__ = track_reader
    arm.start()
    workers = [sub._thread for sub in (arm._subscriber, arm._fsm_subscriber, arm._arm_observer)]
    try:
        assert len(readers) == 3
        assert all(ref().get_qos()[Policy.History] == Policy.History.KeepLast(1) for ref in readers)
        # Prove delivery without relying on version-specific DDS discovery APIs.
        msg = unitree_hg_msg_dds__LowState_()
        msg.tick = 999
        deadline = time.monotonic()+5
        while arm._snapshot().get('source_tick') != 999 and time.monotonic()<deadline:
            assert publisher.Write(msg)
            time.sleep(.01)
        assert arm._snapshot().get('source_tick') == 999, 'LowState discovery/delivery timed out'
        with arm.lock:
            for tick in range(1000, 1050):
                msg.tick = tick
                msg.motor_state[15].q = tick/1000
                assert publisher.Write(msg)
                time.sleep(.001)
            deadline = time.monotonic()+2
            while arm._snapshot().get('source_tick') != 1049 and time.monotonic()<deadline:
                time.sleep(.005)
            assert arm._snapshot()['source_tick'] == 1049
            assert arm._snapshot()['q'][0] == pytest.approx(1.049)
    finally:
        arm.stop()
        arm.stop()
        assert all(not worker.is_alive() for worker in workers)
        publisher.Close()
        DataReader.__init__ = original_init
