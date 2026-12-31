"""Single arm motion owner, with feedback verification and bounded ACP delivery."""
import asyncio
import math
import time
from uuid import uuid4

from skeleton import skeleton_stream
from reset import duration_for_change
from vendor import MoveError, validate_movej, motion_readiness

ACP_TIMEOUT = 120
ARM_ACP_TIMEOUT = 200
POSE_ACP_TIMEOUT = 480
POSE_GRIPPER_TIMEOUT = 30
POSE_GUARD_BUDGET = 5
POSE_ADMISSION_AND_REPORT_BUDGET = 32
ARRIVAL_GRACE = 10
TOLERANCE_DEG = 1
STABILITY_DEG = .2
STABILITY_SECONDS = .5
POSE_PREPARATION_TIMEOUT = 3
# Vendor dq is preserved without a verified unit definition. This is an
# additional raw near-zero gate; stationary position is checked from q itself.
VELOCITY_RAW_TOLERANCE = .05


def arm_feedback(reader):
    sample = reader.sample('joint_state')
    packet = skeleton_stream(sample)
    if not packet['status']['available']:
        raise ValueError('Fresh, supported joint feedback is required')
    joints = {j['idx']: j for j in packet['joints']}
    return sample, [joints[i]['q'] for i in range(14)], [joints[i].get('dq') for i in range(14)]


class ArmCompletion:
    joint_count = 14
    action_prefix = 'tron2_arm_'
    require_ack = False  # Preserve the existing MoveJ completion behavior.

    def __init__(self, reader, report):
        self.reader, self.report = reader, report
        self.active = self.last = self.task = None
        self.closed = False
        self.peer = None
        self.peers = []
        self.gripper_step = None
        self.pose_head = None

    def validate(self, target, duration):
        return validate_movej(target, duration)

    def feedback(self):
        return arm_feedback(self.reader)

    async def send(self, target, duration):
        return await self.reader.send_movej(target, duration)

    def blocked_error(self):
        return MoveError('Arms are busy or require operator verification; no additional motion sent', False)

    def summary(self):
        if not self.active:
            return self.last
        result={key:self.active[key] for key in ('action_id','action','state')}
        if 'sequence' in self.active:
            result.update({k:self.active[k] for k in ('stage','completed_stages','stage_label','stage_kind')})
            result.update({k:self.active['details'][k] for k in ('motion_tool','preset','stages_total')})
        else:
            for key in ('routed_via_intermediate', 'stage', 'completed_stages', 'stages_total',
                        'target_pose', 'stage_target_pose', 'home_source'):
                if key in self.active:
                    result[key] = self.active[key]
                elif key in self.active.get('details', {}):
                    result[key] = self.active['details'][key]
        # Keep ownership visibly blocked while exposing this task's terminal
        # error. Never merge an earlier action's outcome into a current task.
        if self.last and self.last.get('action_id')==self.active['action_id']:
            for key in ('status','error','error_code','arrival_verified','callback_delivered',
                        'motion_sent','motion_may_continue','trajectory_samples_sent','trajectory_diagnostics'):
                if key in self.last:
                    result[key]=self.last[key]
        return result

    async def ensure_available(self):
        # Core can wake its next action before the callback HTTP response has
        # reached us. Wait for that bounded delivery only after verified arrival;
        # reject immediately while moving or when completion is uncertain.
        if self.active and self.active['state'] == 'reporting' \
                and self.active.get('arrival_verified'):
            await asyncio.shield(self.task)
        peers = self.peers + ([self.peer] if self.peer else [])
        for peer in peers:
            if peer.active and peer.active['state'] == 'reporting' and (peer.active.get('target_opening_verified') or peer.active.get('arrival_verified')):
                await asyncio.shield(peer.task)
        if any(peer.closed or peer.active or getattr(peer,'pose_step',None) or getattr(peer, 'recovering', False) or getattr(peer, 'waiting', None) for peer in peers):
            raise MoveError('Gripper or other motion is active or uncertain; no additional motion sent', False)
        if self.closed or self.active:
            raise self.blocked_error()

    async def dispatch(self, action, target, duration, details, *, sequence=None, guard=None):
        await self.ensure_available()
        target, duration = self.validate(target, duration)
        self.feedback()
        future = asyncio.get_running_loop().create_future()
        # A disconnected RPC caller must not cancel the one physical send or
        # abandon its owner. Retrieve a late admission error without hiding it.
        future.add_done_callback(lambda f: f.exception() if not f.cancelled() else None)
        job = {'action_id': ('tron2_pose_' if sequence is not None else self.action_prefix) + uuid4().hex, 'action': action,
               'state': 'awaiting_ack', 'target': list(target), 'duration': duration,
               'details': details, 'admission': future, 'ws': self.reader.ws,
                'serial': self.reader.serial, 'motion_sent': None, 'vendor_acknowledged': False}
        self.active = job
        if sequence is not None:
            job.update(sequence=sequence,guard=guard,cancel_sequence=False,stage=0,completed_stages=0,stage_label=None,stage_kind=None)
        elif 'stages_total' in details:
            job.update(stage=1, completed_stages=0,
                       stage_target_pose=details.get('stage_target_pose', details.get('target_pose')))
        self.task = asyncio.create_task(self._run_sequence(job) if sequence is not None else self._run(job))
        return await asyncio.shield(future)

    async def dispatch_stages(self, action, stages, details):
        """Dispatch a 1- or multi-stage MoveJ sequence under one parent arm_control ACP job."""
        await self.ensure_available()
        if isinstance(stages, list) and len(stages) == 3:
            route = [('workbench_high_retract', 'workbench_high_retract'),
                     ('workbench_intermediate', 'workbench_intermediate'),
                     ('home', 'natural_home')]
            if (action != 'reset' or not isinstance(details, dict)
                    or details.get('routed_via_high_retract') is not True
                    or any(not isinstance(stage, dict) or
                           (stage.get('label'), stage.get('target_pose')) != expected
                           for stage, expected in zip(stages, route))):
                raise ValueError('Three arm stages require a high-retract reset via the workbench intermediate')
        elif not isinstance(stages, list) or not 1 <= len(stages) <= 2:
            raise ValueError('Arm stage sequence must contain 1 or 2 stages')
        validated = []
        for stage in stages:
            target, duration = self.validate(stage['target_q'], stage['duration'])
            validated.append({
                'label': stage.get('label', stage.get('target_pose', 'stage')),
                'target_pose': stage['target_pose'],
                'target_q': list(target),
                'duration': duration,
            })
        _, start_q, _ = self.feedback()
        if action == 'reset_to_work':
            if type(details.get('reset_head')) is not bool:
                raise ValueError('reset_head must be a boolean')
            if details['reset_head']:
                from head import arguments
                from workbench import RUA_WORK_HEAD_PITCH_DEG, RUA_WORK_HEAD_YAW_DEG

                degrees = [RUA_WORK_HEAD_PITCH_DEG, RUA_WORK_HEAD_YAW_DEG]
                if self.pose_head is None or details.get('head_target_deg') != degrees:
                    raise ValueError('Work reset requires the configured head and fixed viewing angles')
                self.pose_head.validate_admission_feedback()
                target, duration = arguments({'pitch_deg': degrees[0], 'yaw_deg': degrees[1]})
                validated.append({'head': True, 'target_pose': 'rua_work_head',
                                  'target_q': target, 'duration': duration})
        future = asyncio.get_running_loop().create_future()
        future.add_done_callback(lambda f: f.exception() if not f.cancelled() else None)
        first = validated[0]
        job = {
            'action_id': self.action_prefix + uuid4().hex,
            'action': action,
            'state': 'awaiting_ack',
            'target': list(first['target_q']),
            'duration': first['duration'],
            'details': dict(details),
            'admission': future,
            'ws': self.reader.ws,
            'serial': self.reader.serial,
            'motion_sent': None,
            'vendor_acknowledged': False,
            'stages': validated,
            'start_q': start_q,
            'stage': 1,
            'completed_stages': 0,
            'stages_total': len(validated),
            'stage_target_pose': first['target_pose'],
            'cancel_requested': False,
        }
        self.active = job
        self.task = asyncio.create_task(self._run_arm_stages(job))
        return await asyncio.shield(future)

    def cancel_arm_stages(self):
        """Prevent sending any subsequent stage of an active multi-stage arm_control job."""
        job = self.active
        if job and job.get('stages') and len(job['stages']) > 1 \
                and (job.get('stage', 0) < len(job['stages']) or job.get('checking_head')) \
                and self.task and not self.task.done() \
                and job['state'] not in ('reporting', 'blocked_requires_operator_check'):
            job['cancel_requested'] = True
            return True
        return False

    async def dispatch_sequence(self, plan, guard):
        import copy
        frames=copy.deepcopy(plan['frames'])
        if not frames or len(frames)>12 or frames[0].get('kind','arm') not in ('arm','home','head','trajectory'):
            raise ValueError('Invalid pose frame count or first stage')
        if plan.get('home_preparation_required',False) is not (frames[0].get('kind')=='home'):
            raise ValueError('Pose home preparation stage missing or unexpected')
        from gripper import command as gripper_command
        budget=float(POSE_ADMISSION_AND_REPORT_BUDGET)
        previous=plan['start_q']
        for index,frame in enumerate(frames):
            kind=frame.get('kind','arm')
            if kind in ('arm','home'):
                if kind=='home' and (index!=0 or frame['joint']!=plan['home_q'] or
                        frame['label']!='prepare_home' or frame['hold']!=0 or
                        frame['time']!=duration_for_change(max(abs(math.degrees(a-b)) for a,b in zip(plan['start_q'],plan['home_q'])))):
                    raise ValueError('Invalid original-home preparation stage')
                self.validate(frame['joint'],frame['time'])
                budget+=frame['time']+ARRIVAL_GRACE+5+self.reader.settings['response_timeout_seconds']
            elif kind=='head':
                if (index!=0 and not (index==1 and frames[0].get('kind')=='home')) or self.pose_head is None or frame['head_joint']!=[0.,0.] or frame['joint']!=previous:
                    raise ValueError('Invalid pose head centering stage')
                self.pose_head.validate(frame['head_joint'],frame['time'])
                budget+=frame['time']+ARRIVAL_GRACE+5+self.reader.settings['response_timeout_seconds']
            elif kind=='trajectory':
                from trajectory import Path
                path=frame.get('path')
                if not isinstance(path,Path) or path.start!=previous or path.target!=frame['joint'] or path.duration!=frame['time']:
                    raise ValueError('Invalid preset trajectory block')
                self.validate(frame['joint'],min(60,frame['time']))
                budget+=frame['time']+ARRIVAL_GRACE+5
            elif kind=='gripper':
                values=frame.get('gripper')
                if (plan.get('preset')!='wave' or self.gripper_step is None or not isinstance(values,dict) or values not in (
                        {'side':'right','opening_mm':85,'speed':100,'force':10},
                        {'side':'right','opening_mm':0,'speed':100,'force':10}) or
                        frame['joint']!=previous or frame['time']!=0 or frame['hold']!=0):
                    raise ValueError('Invalid owned pose gripper stage')
                gripper_command('open',{k:v for k,v in values.items() if k!='side'},'right')
                budget+=POSE_GRIPPER_TIMEOUT
            else:
                raise ValueError('Unsupported pose stage')
            if type(frame['hold']) not in (int,float) or not 0<=frame['hold']<=2:
                raise ValueError('Invalid pose dwell')
            budget+=frame['hold']+POSE_GUARD_BUDGET
            previous=frame['joint']
        if budget>=POSE_ACP_TIMEOUT:
            raise ValueError('Pose exceeds ACP time budget; no motion sent')
        details={k:copy.deepcopy(v) for k,v in plan.items() if k not in ('frames','waypoints')}
        details['stages_total']=len(frames)
        details['worst_case_budget_seconds']=round(budget,1)
        return await self.dispatch('pose',plan['start_q'],min(60,frames[0]['time']),details,
                                   sequence=frames,guard=guard)

    def cancel_sequence(self):
        if self.active and self.active.get('sequence') is not None and self.task and not self.task.done() and self.active['state'] not in ('reporting','blocked_requires_operator_check'):
            self.active['cancel_sequence']=True
            return True
        return False

    def _sequence_feedback(self, job, expected, *, centering=False):
        if self.closed or self.active is not job or not self.reader.connected or \
                self.reader.ws is not job['ws'] or self.reader.serial!=job['serial']:
            raise ValueError('Pose connection/owner changed; remaining frames cancelled')
        sample,q,dq=self.feedback()
        packet=skeleton_stream(sample)
        head=[j for j in packet['joints'] if j['idx']>=14]
        expected_head = job['details'].get('start_head_q',[0.,0.]) if centering else [0.,0.]
        if len(head)!=2 or any(abs(math.degrees(j['q']-target))>TOLERANCE_DEG or j.get('dq') is None or abs(j['dq'])>.05
                              for j,target in zip(head,expected_head)):
            raise ValueError('Head moved outside preset admission range; remaining frames cancelled')
        if len(dq)!=14 or any(v is None or abs(v)>.05 for v in dq) or \
                max(abs(math.degrees(a-b)) for a,b in zip(q,expected))>1:
            raise ValueError('Pose start/waypoint feedback changed; remaining frames cancelled')

    async def _run_sequence(self, job):
        # One read-only feedback lease covers head centering, continuous output
        # and gripper barriers; restore cadence on all terminal paths.
        with self.reader.pose_feedback():
            await self._run_sequence_owned(job)

    async def verify_pose_start(self,job):
        """Read-only stationary start verification under the pose owner before motion."""
        until=time.monotonic()+POSE_PREPARATION_TIMEOUT
        stamp=None;window=[]
        while time.monotonic()<until:
            if job['cancel_sequence']:
                raise MoveError('Pose cancelled before home verification; no motion sent',False,'pose_preparation_cancelled')
            self._sequence_feedback(job,job['details']['start_q'],centering=True)
            sample,q,dq=arm_feedback(self.reader)
            current=sample['data'].get('robot_timestamp');age=sample.get('reception_age_seconds')
            if type(current) not in (int,float) or not math.isfinite(current) or stamp is not None and current<stamp:
                raise ValueError('Home verification timestamp invalid or regressed')
            status=self.reader.sample('robot_status')
            if not status['available'] or not motion_readiness(status['data'])['ready'] or status['data'].get('motor')!='OK':
                raise ValueError('Robot no longer ready before pose preparation')
            if not job['details'].get('home_preparation_required',False) and max(abs(math.degrees(a-b)) for a,b in zip(q,job['details']['home_q']))>TOLERANCE_DEG:
                raise ValueError('Arms left home before pose; no motion sent')
            if (stamp is None or current>stamp) and type(age) in (int,float) and 0<=age<=.35:
                if window and max(abs(math.degrees(a-b)) for a,b in zip(q,window[0][1]))>STABILITY_DEG:
                    window=[]
                window.append((time.monotonic(),q));stamp=current
                if len(window)>=3 and window[-1][0]-window[0][0]>=STABILITY_SECONDS:return
            await asyncio.sleep(.02)
        raise ValueError('Advancing stationary home feedback not verified; no pose motion sent')

    async def _run_sequence_owned(self, job):
        admitted=False;status='error';safe_end=False;any_sent=False
        result={'arrival_verified':False}
        expected=job['details']['start_q']
        try:
            await self.verify_pose_start(job)
            if not job['details'].get('home_preparation_required',False):
                result['preparation_home_verified']=True
            for index,frame in enumerate(job['sequence']):
                kind=frame.get('kind','arm')
                # A lifecycle stop never creates another motor command.
                if job['cancel_sequence']:
                    self._sequence_feedback(job,expected,centering=kind in ('home','head'))
                    status='cancelled';safe_end=True
                    break
                await job['guard']()
                self._sequence_feedback(job,expected,centering=kind in ('home','head'))
                if job['cancel_sequence']:
                    status='cancelled';safe_end=True
                    break
                job.update(stage=index+1,stage_label=frame['label'],stage_kind=kind,
                           target=list(frame['joint']),duration=frame['time'],
                           state='awaiting_ack',vendor_acknowledged=False)
                if kind=='gripper':
                    job['state']='gripper_step'
                    try:
                        step=await asyncio.wait_for(self.gripper_step(self,job,frame,
                            lambda:self._sequence_feedback(job,expected)),POSE_GRIPPER_TIMEOUT)
                    except asyncio.TimeoutError as exc:
                        raise ValueError('Pose gripper step timed out; no following gripper or arm motion sent') from exc
                    if step.get('cancelled_before_send'):
                        status='cancelled';safe_end=True
                        break
                    if step.get('target_opening_verified') is not True:
                        raise ValueError('Pose gripper target not verified; remaining stages cancelled')
                    job['vendor_acknowledged']=step.get('vendor_acknowledged',False)
                    job.setdefault('gripper_results',[]).append(step)
                elif kind=='trajectory':
                    from trajectory import run
                    job['motion_sent']=False
                    def on_submission(reply):
                        nonlocal admitted,any_sent
                        any_sent=True
                        job['motion_sent']=True
                        job['state']='moving'
                        if not admitted:
                            admitted=True
                            job['admission'].set_result({**reply,'action_id':job['action_id'],'action':'pose',
                                'preset':job['details']['preset'],'side':job['details']['side'],
                                'state':'moving','arrival_verified':False,'stages_total':len(job['sequence']),
                                'completion_protocol':'acp'})
                    try:
                        await run(self,job,frame,on_submission)
                    finally:
                        if job['motion_sent'] is not False:
                            any_sent=True if any_sent is True or job['motion_sent'] is True else None
                else:
                    previous_sent=any_sent
                    any_sent=True if previous_sent is True else None  # Outcome unknown until exact ACK.
                    try:
                        reply=(await self.pose_head.send(frame['head_joint'],job['duration']) if kind=='head'
                               else await self.send(job['target'],job['duration']))
                    except (ValueError,OSError) as exc:
                        if not admitted and (getattr(exc,'motion_sent',None) is False or getattr(exc,'code',None)=='vendor_rejected'):
                            self.active=None
                            job['admission'].set_exception(exc)
                            return
                        if getattr(exc,'motion_sent',None) is False:any_sent=previous_sent
                        elif getattr(exc,'motion_sent',None) is True:any_sent=True
                        job['motion_sent']=any_sent
                        if not admitted:
                            admitted=True
                            job['admission'].set_result({'action_id':job['action_id'],'action':'pose',
                                'preset':job['details']['preset'],'state':'blocked_requires_operator_check',
                                'motion_sent':any_sent,'arrival_verified':False,'completion_protocol':'acp'})
                        raise ValueError('Pose stage acknowledgement failed; remaining frames cancelled: '+str(exc)) from exc
                    any_sent=True if reply.get('motion_sent') is True or previous_sent is True else None
                    job['motion_sent']=any_sent
                    job['vendor_acknowledged']=reply.get('status')=='accepted'
                    if not job['vendor_acknowledged']:
                        raise ValueError('Pose requires an exact positive acknowledgement for every stage')
                    job['state']='moving'
                    if not admitted:
                        admitted=True
                        job['admission'].set_result({**reply,'action_id':job['action_id'],'action':'pose',
                            'preset':job['details']['preset'],'side':job['details']['side'],
                            'state':'moving','motion_sent':any_sent,'arrival_verified':False,
                            'stages_total':len(job['sequence']),'completion_protocol':'acp'})
                    if kind=='head':
                        head_job={**job,'target':list(frame['head_joint'])}
                        await self.pose_head.wait_for_arrival(head_job)
                        # Arms must still match the pre-centering observation.
                        self._sequence_feedback(job,expected)
                        job['head_center_verified']=True
                    else:
                        await self.wait_for_arrival(job)
                        if kind=='home':
                            self._sequence_feedback(job,job['target'],centering=True)
                            result['preparation_home_verified']=True
                job['completed_stages']=index+1
                expected=list(job['target'])
                until=time.monotonic()+frame['hold']
                while time.monotonic()<until and not job['cancel_sequence']:
                    self._sequence_feedback(job,expected)
                    await asyncio.sleep(min(.05,max(0,until-time.monotonic())))
            else:
                self._sequence_feedback(job,job['details']['home_q'])
                status='completed';safe_end=True
                result.update(arrival_verified=True,reset_verified=True,at_home=True,
                    verification=('trajectory_terminal_advancing_stationary_feedback_then_home'
                        if job['details'].get('execution')=='time_indexed_quintic_servoj' else
                        'every_stage_duration_elapsed_and_post_ack_stable_feedback_then_home'))
            if status=='cancelled':
                result.update(cancelled_remaining_stages=True,segment_arrival_verified=True,
                    message='后续动作段已取消；反馈确认停在最近已到位动作段，未自动回正')
        except asyncio.CancelledError:
            result['error']='Driver stopping; pose may continue; no remaining frames sent'
        except (ValueError,OSError) as exc:
            result.update(error=str(exc),error_code=getattr(exc,'code',None),
                          cancelled_remaining_stages=True)
            if getattr(exc,'code',None)=='trajectory_cancelled':
                status='cancelled'  # Output stopped; safe_end intentionally remains false.
        finally:
            if self.active is not job:return
            if not admitted:
                # Pure pre-send failure creates no ACP job or sticky owner.
                if any_sent is False:
                    self.active=None
                    if not job['admission'].done():job['admission'].set_exception(MoveError(result.get('error','Pose stopped before dispatch'),False))
                    return
                if not job['admission'].done():
                    admitted=True
                    job['admission'].set_result({'action_id':job['action_id'],'action':'pose',
                        'preset':job['details']['preset'],'state':'blocked_requires_operator_check',
                        'motion_sent':any_sent,'arrival_verified':False,'completion_protocol':'acp'})
            result.update({k:v for k,v in job['details'].items() if k not in ('start_q','home_q')})
            result.update(action='pose',joint_count=14,completion_protocol='acp',
                head_center_verified=job.get('head_center_verified',False) or status=='completed',
                trajectory_samples_sent=job.get('trajectory_samples_sent',0),
                trajectory_diagnostics=job.get('trajectory_diagnostics',[]),
                stage_label=job.get('stage_label'),stage_kind=job.get('stage_kind'),
                gripper_steps=job.get('gripper_results',[]),
                **({'gripper_step_error':job['gripper_step_error']} if 'gripper_step_error' in job else {}),
                motion_sent=any_sent,vendor_acknowledged=job['vendor_acknowledged'],
                completed_stages=job['completed_stages'],motion_may_continue=not safe_end)
            job['arrival_verified']=safe_end
            job['state']='reporting'
            delivered=False
            try:delivered=await self.report(job['action_id'],status,result)
            except Exception:pass
            self.last={'action_id':job['action_id'],'action':'pose','status':status,
                       'callback_delivered':delivered,**result}
            if safe_end and delivered:self.active=None
            else:job['state']='blocked_requires_operator_check'

    async def wait_for_arrival(self, job):
        # Never finish before the nominal duration after ACK. Pose sequences can
        # accumulate stationary post-ACK samples during that duration, avoiding
        # an extra fixed pause at every waypoint. Other arm/head calls retain
        # their existing strictly post-duration verification window.
        started = time.monotonic()
        not_before = started + job['duration']
        deadline = not_before + ARRIVAL_GRACE
        last_at = self.reader.joints_at
        last_vendor = (self.reader.sample('joint_state').get('data') or {}).get('robot_timestamp')
        window = []
        while time.monotonic() < deadline:
            if job.get('cancel_requested'):
                raise ValueError('Arm control stopped during stage %d; remaining stages cancelled; motion may continue' % job.get('stage', 1))
            if not self.reader.connected or self.reader.ws is not job['ws'] \
                    or self.reader.serial != job['serial']:
                raise ValueError('Robot disconnected or connection changed during motion')
            sample, q, dq = self.feedback()
            at = self.reader.joints_at
            if at != last_at:
                last_at = at
                if job.get('sequence') is not None:
                    stamp=(sample.get('data') or {}).get('robot_timestamp')
                    if type(stamp) not in (int,float) or not math.isfinite(stamp) or last_vendor is None or stamp<=last_vendor:
                        window=[]
                        await asyncio.sleep(.05)
                        continue
                    last_vendor=stamp
                now = time.monotonic()
                error = max(abs(math.degrees(a-b)) for a, b in zip(q, job['target']))
                slow = (len(dq)==14 and all(v is not None and abs(v)<=VELOCITY_RAW_TOLERANCE for v in dq)) if job.get('sequence') is not None else all(v is None or abs(v) <= VELOCITY_RAW_TOLERANCE for v in dq)
                sequence = job.get('sequence') is not None
                if (now < not_before and not sequence) or error > TOLERANCE_DEG or not slow:
                    window = []
                else:
                    if window and max(abs(math.degrees(a-b)) for a,b in zip(q, window[0][1])) > STABILITY_DEG:
                        window = []
                    window.append((now, q))
                    if now >= not_before and len(window) >= 3 and now-window[0][0] >= STABILITY_SECONDS:
                        return {'arrival_verified': True, 'max_error_deg': error,
                                'tolerance_deg': TOLERANCE_DEG, 'verified_samples': len(window),
                                'verification': 'duration_elapsed_and_post_ack_stable_feedback' if sequence else 'post_duration_stable_feedback'}
            await asyncio.sleep(.05)
        raise ValueError('Arrival verification timed out; motion may still be active')

    async def _run(self, job):
        admitted = False
        result = {'arrival_verified': False}
        status = 'error'
        try:
            try:
                reply = await self.send(job['target'], job['duration'])
            except MoveError as exc:
                if exc.motion_sent is False or exc.code == 'vendor_rejected':
                    self.active = None
                    job['admission'].set_exception(exc)
                    return
                # The send/ACK result is unknown. Keep ownership, return a
                # tracking ID, verify feedback, and never resend the command.
                reply = {'status': 'ack_unverified', 'motion_sent': exc.motion_sent,
                         'arrival_verified': False, 'message': str(exc)}
            job['state'] = 'moving'
            job['motion_sent'] = reply.get('motion_sent')
            job['vendor_acknowledged'] = reply.get('status') != 'ack_unverified'
            admitted = True
            job['admission'].set_result({**reply, **job['details'], 'action': job['action'],
                'action_id': job['action_id'], 'state': 'moving', 'joint_count': self.joint_count,
                'time': job['duration'], 'arrival_verified': False,
                'completion_protocol': 'acp',
                **({'stage': job['stage'], 'stage_target_pose': job['stage_target_pose']} if 'stage' in job else {}),
                **({'reset_verified': False, 'at_home': None} if job['action'] == 'reset' else {})})
            if self.require_ack and reply.get('status') == 'ack_unverified':
                raise ValueError('Head acknowledgement unknown; position alone cannot confirm this command')
            result = await self.wait_for_arrival(job)
            if 'completed_stages' in job:
                job['completed_stages'] = 1
            status = 'completed'
        except asyncio.CancelledError:
            result = {'arrival_verified': False, 'error': 'Driver stopping; motion may continue'}
        except (ValueError, OSError) as exc:
            result = {'arrival_verified': False, 'error': str(exc), 'error_code':getattr(exc,'code',None)}
        finally:
            if self.active is not job:
                return
            if not admitted and not job['admission'].done():
                job['admission'].set_exception(MoveError('Motion result unknown; driver stopping', None))
            result.update(job['details'])
            result.update(action=job['action'], joint_count=self.joint_count, completion_protocol='acp')
            result.update(motion_sent=job['motion_sent'],vendor_acknowledged=job['vendor_acknowledged'])
            if 'stage' in job:
                result.update(stage=job['stage'], completed_stages=job['completed_stages'],
                              stage_target_pose=job['stage_target_pose'])
            if job['action'] == 'reset':
                # The dispatched reset target came from the validated home file.
                # Verify it using the same multi-frame, post-duration feedback;
                # an ACK or a cached pre-motion sample cannot mark it at home.
                result['reset_verified'] = status == 'completed' and result['arrival_verified'] is True
                result['at_home'] = True if result['reset_verified'] else None
            result['motion_may_continue'] = status != 'completed'
            job['arrival_verified'] = result['arrival_verified']
            job['state'] = 'reporting'
            delivered = False
            try:
                delivered = await self.report(job['action_id'], status, result)
            except Exception:
                # Delivery failure cannot crash the sensor/robot reader tasks.
                pass
            self.last = {'action_id': job['action_id'], 'action': job['action'],
                         'status': status, 'callback_delivered': delivered, **result}
            if status == 'completed' and delivered:
                self.active = None
            else:
                # Core may release its barrier after an error/timeout. Retain
                # the local owner because that does not physically stop arms.
                job['state'] = 'blocked_requires_operator_check'

    def _check_arm_waypoint(self, job, index):
        """Check the preceding arm pose, including across an awaited MoveH mode probe."""
        work = job['action'] == 'reset_to_work'
        if work and (job['cancel_requested'] or self.closed or self.active is not job or not self.reader.connected
                     or self.reader.ws is not job['ws'] or self.reader.serial != job['serial']
                     or self.reader.configuration.get('state') != 'identified'):
            raise MoveError('Work reset stopped or robot configuration changed', False)
        if self.reader.configuration.get('mode') != 'upper_limb':
            raise ValueError('Robot configuration is no longer DACH upper_limb before stage %d' % (index + 1))
        robot_status = self.reader.sample('robot_status')
        if not robot_status['available'] or not motion_readiness(robot_status['data'])['ready']:
            raise ValueError('Robot motion readiness no longer valid before stage %d; remaining stages cancelled' % (index + 1))
        _, q, dq = self.feedback()
        expected = job['stages'][index - 1]['target_q'] if index else job['start_q']
        if (max(abs(math.degrees(a - b)) for a, b in zip(q, expected)) > TOLERANCE_DEG
                or not all(v is None or abs(v) <= VELOCITY_RAW_TOLERANCE for v in dq)):
            raise ValueError('Stage %d posture drifted before stage %d; remaining stages cancelled' % (index, index + 1))
        if work and job['details']['reset_head']:
            if self.pose_head.closed or self.pose_head.active or self.pose_head.recovering:
                raise MoveError('Head owner unavailable during work reset', False)
            self.pose_head.validate_admission_feedback()

    async def _run_arm_stages(self, job):
        admitted = False
        result = {'arrival_verified': False}
        status = 'error'
        any_sent = False
        try:
            work = job['action'] == 'reset_to_work'
            if work and job['details']['reset_head']:
                # Refuse a known VR conflict before moving either arm. MoveH probes again at send time.
                await self.reader.head_control_status()
            for index, stage_spec in enumerate(job['stages']):
                head_stage = stage_spec.get('head', False)
                stage_num = index + 1
                if job['cancel_requested']:
                    if not admitted:
                        raise MoveError('Arm control stopped before dispatch; no motion sent', False)
                    raise ValueError('Arm control stopped before stage %d; remaining stages cancelled' % stage_num)
                if self.closed or self.active is not job or not self.reader.connected \
                        or self.reader.ws is not job['ws'] or self.reader.serial != job['serial']:
                    if not admitted:
                        raise MoveError('Robot connection changed before dispatch; no motion sent', False)
                    raise ValueError('Robot disconnected or connection changed before stage %d' % stage_num)
                if index or work:
                    self._check_arm_waypoint(job, index)
                job.update(
                    stage=stage_num,
                    stage_target_pose=stage_spec['target_pose'],
                    target=list(stage_spec['target_q']),
                    duration=stage_spec['duration'],
                    state='awaiting_ack',
                    vendor_acknowledged=False,
                )
                previous_sent = any_sent
                any_sent = True if previous_sent is True else None
                try:
                    if head_stage:
                        def before_moveh():
                            self._check_arm_waypoint(job, index)
                            job['checking_head'] = False

                        job['checking_head'] = True
                        reply = await self.pose_head.send(job['target'], job['duration'], guard=before_moveh)
                    else:
                        reply = await self.send(job['target'], job['duration'])
                except MoveError as exc:
                    if not admitted and (exc.motion_sent is False or exc.code == 'vendor_rejected'):
                        self.active = None
                        job['admission'].set_exception(exc)
                        return
                    if exc.motion_sent is False:
                        any_sent = previous_sent
                    elif exc.motion_sent is True:
                        any_sent = True
                    job['motion_sent'] = any_sent
                    if not admitted:
                        admitted = True
                        job['admission'].set_result({
                            'status': 'ack_unverified', 'motion_sent': any_sent,
                            'arrival_verified': False, 'message': str(exc),
                            **job['details'], 'action': job['action'],
                            'action_id': job['action_id'], 'state': 'blocked_requires_operator_check',
                            'joint_count': self.joint_count,
                            'time': sum(s['duration'] for s in job['stages']),
                            'stage': stage_num, 'stages_total': job['stages_total'],
                            'stage_target_pose': stage_spec['target_pose'],
                            'completion_protocol': 'acp',
                            **({'reset_verified': False, 'at_home': None} if job['action'] == 'reset' else {}),
                        })
                    if head_stage:
                        raise
                    raise ValueError('Stage %d acknowledgement failed; remaining stages cancelled: %s' % (stage_num, exc)) from exc
                any_sent = True if (isinstance(reply, dict) and reply.get('motion_sent') is True) or previous_sent is True else None
                job['motion_sent'] = any_sent
                job['vendor_acknowledged'] = isinstance(reply, dict) and reply.get('status') == 'accepted'
                if not job['vendor_acknowledged']:
                    if not admitted:
                        admitted = True
                        job['admission'].set_result({
                            'status': 'ack_unverified', 'motion_sent': any_sent,
                            'arrival_verified': False,
                            **job['details'], 'action': job['action'],
                            'action_id': job['action_id'], 'state': 'blocked_requires_operator_check',
                            'joint_count': self.joint_count,
                            'time': sum(s['duration'] for s in job['stages']),
                            'stage': stage_num, 'stages_total': job['stages_total'],
                            'stage_target_pose': stage_spec['target_pose'],
                            'completion_protocol': 'acp',
                            **({'reset_verified': False, 'at_home': None} if job['action'] == 'reset' else {}),
                        })
                    command = 'MoveH' if head_stage else 'MoveJ'
                    raise ValueError('Stage %d requires an explicit positive %s acknowledgement; remaining stages cancelled' % (stage_num, command))
                job['state'] = 'moving'
                if not admitted:
                    admitted = True
                    job['admission'].set_result({
                        **reply, **job['details'], 'action': job['action'],
                        'action_id': job['action_id'], 'state': 'moving',
                        'joint_count': self.joint_count,
                        'time': sum(s['duration'] for s in job['stages']),
                        'stage': stage_num, 'stages_total': job['stages_total'],
                        'stage_target_pose': stage_spec['target_pose'],
                        'arrival_verified': False, 'completion_protocol': 'acp',
                        **({'reset_verified': False, 'at_home': None} if job['action'] == 'reset' else {}),
                    })
                if head_stage:
                    stage_result = await self.pose_head.wait_for_arrival(job)
                else:
                    stage_result = await self.wait_for_arrival(job)
                if work and stage_num == job['stages_total']:
                    self._check_arm_waypoint(job, index if head_stage else stage_num)
                job['completed_stages'] = stage_num
            result = dict(stage_result)
            status = 'completed'
        except asyncio.CancelledError:
            result = {'arrival_verified': False, 'error': 'Driver stopping; motion may continue'}
        except (ValueError, OSError) as exc:
            if not admitted and work and any_sent is False and not isinstance(exc, MoveError):
                exc = MoveError(str(exc), False)
            if not admitted and getattr(exc, 'motion_sent', None) is False:
                self.active = None
                if not job['admission'].done():
                    job['admission'].set_exception(exc)
                return
            result = {'arrival_verified': False, 'error': str(exc), 'error_code': getattr(exc, 'code', None)}
        finally:
            if self.active is not job:
                return
            if not admitted and not job['admission'].done():
                job['admission'].set_exception(MoveError('Motion result unknown; driver stopping', None))
            result.update(job['details'])
            result.update(
                action=job['action'],
                joint_count=self.joint_count,
                completion_protocol='acp',
                motion_sent=job['motion_sent'],
                vendor_acknowledged=job['vendor_acknowledged'],
                stage=job['stage'],
                completed_stages=job['completed_stages'],
                stages_total=job['stages_total'],
                stage_target_pose=job['stage_target_pose'],
            )
            if job['action'] == 'reset':
                result['reset_verified'] = status == 'completed' and result['arrival_verified'] is True
                result['at_home'] = True if result['reset_verified'] else None
            result['motion_may_continue'] = status != 'completed'
            job['arrival_verified'] = result['arrival_verified']
            job['state'] = 'reporting'
            delivered = False
            try:
                delivered = await self.report(job['action_id'], status, result)
            except Exception:
                pass
            self.last = {'action_id': job['action_id'], 'action': job['action'],
                         'status': status, 'callback_delivered': delivered, **result}
            if status == 'completed' and delivered:
                self.active = None
            else:
                job['state'] = 'blocked_requires_operator_check'

    async def close(self):
        self.closed = True
        if self.task and not self.task.done():
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
        if self.active and not self.active['admission'].done():
            self.active['admission'].set_exception(MoveError('Driver stopped before dispatch', False))
            self.active = None


class MotionPeers:
    """Present the arm/head owners as one peer to existing gripper guards."""
    def __init__(self, *owners):
        self.owners = owners

    @property
    def active(self):
        return next((owner.active for owner in self.owners if owner.active), None)

    @property
    def task(self):
        return next((owner.task for owner in self.owners if owner.active), None)

    @property
    def closed(self):
        return any(owner.closed for owner in self.owners)
