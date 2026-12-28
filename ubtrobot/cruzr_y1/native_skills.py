"""Installed firmware workflow protocol; original controllers retain hardware."""
import json
import threading

from firmware_rpc import FirmwareError

CATALOG = 'rosa.behavior.grpc.SkillCatalog'
STORE = 'rosa.behavior.grpc.WorkflowStore'
SCHEDULER = 'rosa.behavior.grpc.WorkflowScheduler'
TERMINAL = ('succeeded', 'failed', 'stopped')
# WorkflowState in protocol/firmware-0.10.json. An interrupted workflow waits to
# be restored, so it has not ended.
STATES = TERMINAL + ('pending', 'running', 'pausing', 'paused', 'restoring', 'resuming', 'stopping', 'interrupted')
# The tasks that make an arm hold itself again after it was led by hand.
LEAD_THROUGH_EXITS = ('lead_through_stop_left_arm', 'lead_through_stop_right_arm')


class NativeSkills:
    def __init__(self, rpc):
        self.rpc, self.lock, self.jobs = rpc, threading.RLock(), {}

    def assert_factory_idle(self):
        state = self.rpc.call('discovered', SCHEDULER, 'InFlightWorkflowStatus')
        if 'current_none' in state:
            return
        current = state.get('current')
        if current and current.get('state') in ('WORKFLOW_STATE_SUCCEEDED', 'WORKFLOW_STATE_FAILED', 'WORKFLOW_STATE_STOPPED'):
            return
        raise RuntimeError('factory_workflow_busy_or_state_unknown; stop the operator workflow before taking control')

    def navigation_diagnostics(self):
        """Best-effort observations after failure; never reset/retry navigation."""
        result={}
        for key,board,service,method in (
                ('pnc','navigator','rosanext.navigation.grpc.Navigator','GetStatus'),
                ('localization','slam','rosanext.navigation.grpc.Localizer','GetStatus'),
                ('mapping','slam','rosanext.navigation.grpc.Mapper','GetStatus'),
                ('chassis','navigation','rosa.hardware.grpc.Chassis','ObserveStatus')):
            try:
                raw=self.rpc.call(board,service,method,timeout=.5)
                result[key]=raw.get('current') if key=='chassis' else raw.get('value')
            except Exception:
                result[key]={'available':False}
        return result

    def call(self, method, params):
        if method == 'skills.list':
            skills = self.rpc.call('discovered', CATALOG, 'ListSkills')['ok']['value']
            return {'skills': [s for s in skills if s['metadata']['skill_id'] in ('Navigation', 'Localization', 'Lift', 'Motion')]}
        ident = params.get('action_id')
        if method == 'skills.start':
            kind, instruction = params.get('skill'), params.get('instruction')
            if kind not in ('Navigation', 'Localization', 'Lift', 'Motion') or not isinstance(instruction, dict):
                raise ValueError('unsupported_skill_or_instruction')
            if not isinstance(ident, str) or not ident:
                raise ValueError('invalid_or_duplicate_action_id')
            with self.lock:
                if ident in self.jobs:
                    raise ValueError('invalid_or_duplicate_action_id')
                # An arm must not be left giving way because the outcome of some
                # other task was lost. Its exit only waits for a submission in
                # progress; assert_factory_idle below still has to find the
                # factory scheduler empty. Everything else stays gated.
                leaving = kind == 'Motion' and instruction.get('actionId') in LEAD_THROUGH_EXITS
                if any(j['state'] == 'starting' if leaving else j['state'] not in TERMINAL
                       for j in self.jobs.values()):
                    raise RuntimeError(
                        'workflow_active_or_outcome_unknown; an unknown start outcome keeps'
                        ' motion gated until the driver container is restarted')
                # Reserve slot while preflight/create RPCs run outside self.lock.
                self.jobs[ident] = {'action_id': ident, 'workflow_id': None, 'skill': kind, 'state': 'starting'}
            created = None
            create_attempted = False
            try:
                matches = [s for s in self.call('skills.list', {})['skills'] if s['metadata']['skill_id'] == kind]
                if not matches or len({s['package_id'] for s in matches}) != 1:
                    raise RuntimeError('skill_missing_or_ambiguous')
                self.assert_factory_idle()
                chosen = max(matches, key=lambda s: s['metadata'].get('version', 0))
                ref = {'package_id': chosen['package_id'], 'skill_id': kind,
                       'version': chosen['metadata'].get('version', 0)}
                create_attempted = True
                created = self.rpc.call('discovered', STORE, 'CreateWorkflow', {'input': {
                    'name': 'Phanthy Motus '+ident, 'description': 'Cruzr Y1 driver owned workflow',
                    'spec': {'mode': 'WORKFLOW_MODE_SINGLE_SKILL', 'single_skill': {
                        'skill_ref': ref, 'preset_instruction': json.dumps(instruction, allow_nan=False)}}}})['ok']
                with self.lock:
                    job = {'action_id': ident, 'workflow_id': created['id'], 'skill': kind, 'state': 'starting'}
                    self.jobs[ident] = job
                # Save workflow before submission; do not retry a timed out start.
                self.rpc.call('discovered', SCHEDULER, 'StartWorkflow', {'workflow_id': created['id']})
                with self.lock:
                    if self.jobs[ident]['state'] == 'starting':
                        self.jobs[ident]['state'] = 'running'
                    return dict(self.jobs[ident])
            except Exception as exc:
                if created is None:
                    # Preflight failures and explicit firmware rejection are
                    # terminal: no workflow can be running for this action id.
                    # A transport failure during CreateWorkflow is ambiguous,
                    # so retain an unknown reservation and keep motion gated.
                    rejected = isinstance(exc, FirmwareError)
                    state = 'failed' if not create_attempted or rejected else 'unknown'
                    with self.lock:
                        self.jobs[ident] = {
                            'action_id': ident,
                            'workflow_id': None,
                            'skill': kind,
                            'state': state,
                            'error': str(exc),
                        }
                else:
                    # Only the scheduler's own refusal proves nothing was started.
                    refused = isinstance(exc, FirmwareError) and exc.reason == 'start_workflow_error'
                    with self.lock:
                        if self.jobs[ident]['state'] == 'starting':
                            self.jobs[ident].update(state='failed' if refused else 'unknown', error=str(exc))
                raise
        with self.lock:
            if ident not in self.jobs:
                raise ValueError('unknown_driver_workflow')
            job_snap = dict(self.jobs[ident])
            if not job_snap.get('workflow_id'):
                if job_snap['state'] in TERMINAL:
                    if method == 'skills.stop':
                        return {**job_snap, 'accepted': True}
                    return job_snap
                raise RuntimeError(
                    'workflow_start_outcome_unknown; driver admission retained until the'
                    ' driver container is restarted')
        if method == 'skills.status':
            if job_snap['state'] in TERMINAL:
                return job_snap
            response = self.rpc.call('discovered', SCHEDULER, 'ObserveWorkflowStatus', {'workflow_id': job_snap['workflow_id']})
            if 'current' not in response:
                raise RuntimeError('workflow_status_stale')
            status = response['current']
            if status.get('workflow_id', job_snap['workflow_id']) != job_snap['workflow_id']:
                raise RuntimeError('workflow_status_for_another_workflow')
            state = str(status.get('state')).removeprefix('WORKFLOW_STATE_').lower()
            if state not in STATES:
                raise RuntimeError('workflow_state_unknown:' + state[:40])
            result = status.get('active_skill_status', {}).get('success_result') or status.get('failure')
            progress = status.get('active_skill_status', {}).get('progress')
            diagnostics = self.navigation_diagnostics() if job_snap['skill'] == 'Navigation' and state == 'failed' else None
            with self.lock:
                job = self.jobs[ident]
                job['state'] = state
                job['result'] = result
                job['progress'] = progress
                if diagnostics is not None:
                    job['diagnostics'] = diagnostics
                return dict(job)
        operations = {'skills.stop': 'StopWorkflow', 'skills.pause': 'PauseWorkflow', 'skills.resume': 'ResumeWorkflow'}
        if method == 'skills.stop' and job_snap['state'] in TERMINAL:
            return {**job_snap, 'accepted': True}
        if method not in operations:
            raise ValueError('unsupported_skill_operation')
        self.rpc.call('discovered', SCHEDULER, operations[method], {'workflow_id': job_snap['workflow_id']})
        return {**job_snap, 'accepted': True}
