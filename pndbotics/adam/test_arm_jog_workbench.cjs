// Offline Workbench contract checks with a fixture DOM and host MessagePort.
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {test} = require('node:test');
const vm = require('node:vm');

const html = readFileSync(join(__dirname, 'arm_jog_workbench.html'), 'utf8');
const script = html.split('<script>')[1].split('</script>')[0];

function fixture() {
  const elements = new Map();
  const groups = {'[data-dry-run]': [], '[data-real-feedback]': [], '[data-motion]': [], '[data-target]': []};
  for (const tag of html.matchAll(/<[^>]+\bid="([^"]+)"[^>]*>/g)) {
    const element = {
      options: [], files: [], value: '', listeners: {}, hidden: /\bhidden\b/.test(tag[0]),
      addEventListener(type, callback) { this.listeners[type] = callback; },
      replaceChildren(...options) { this.options = options; this.value = options[0]?.value ?? ''; },
      reportValidity() { return true; },
    };
    for (const name of Object.keys(groups)) {
      if (tag[0].includes(name.slice(1, -1))) groups[name].push(element);
    }
    elements.set(tag[1], element);
  }
  const get = id => elements.get(id);
  get('side').value = 'left';
  const parent = {};
  const events = {};
  let poll;
  vm.runInNewContext(script, {
    document: {
      getElementById: get, querySelectorAll: selector => groups[selector],
      addEventListener() {},
    },
    Option: class { constructor(label, value) { this.label = label; this.value = String(value); } },
    window: {addEventListener(type, callback) { events[type] = callback; }},
    parent,
    performance,
    setInterval(callback) { poll = callback; },
    setTimeout,
    clearTimeout,
  });
  const calls = [];
  const port = {postMessage: request => calls.push(request)};
  events.message({source: parent, data: {protocol: 'motus.workbench/1'}, ports: [port]});
  const respond = async result => {
    port.onmessage({data: {id: calls.at(-1).id, result}});
    await new Promise(resolve => setImmediate(resolve));
  };
  return {get, calls, respond, poll: () => poll()};
}

const feedback = {
  success: true, mode: 'real_read_only', control_state: 'READ_ONLY', feedback_fresh: true,
  feedback_age_ms: 12.1, lowstate_tick: 93, lowstate_mode_pr: 1,
  joints: {left_elbow: {
    label: '左肘', index: 20, measured_deg: 25, dq_rad_s: 0.5, ddq_rad_s2: -0.2,
    tau_est_nm: 2.75, motor_mode: 2, motor_state: 312,
  }},
};

test('real feedback displays dynamics and removes expired values without enabling controls', async () => {
  const {get, calls, respond, poll} = fixture();
  await respond(feedback);
  assert.match(get('mode').textContent, /REAL READ-ONLY/);
  assert.equal(get('motion-readiness').hidden, true);
  assert.equal(get('jog-controls').hidden, true);
  assert.equal(get('actual').textContent, '25.00°');
  assert.equal(get('velocity').textContent, '0.500 rad/s');
  assert.equal(get('acceleration').textContent, '-0.200 rad/s²');
  assert.equal(get('torque').textContent, '2.750 N·m');
  assert.equal(get('feedback-age').textContent, '12.1 ms');
  assert.match(get('raw-state').textContent, /tick 93.*state 312/);
  assert.equal(get('prepare').disabled, true);
  assert.equal(get('plus').disabled, true);
  get('plus').listeners.click();

  const pending = poll();
  await respond({...feedback, feedback_fresh: false, feedback_error: 'feedback_stale'});
  await pending;
  for (const id of ['actual', 'velocity', 'acceleration', 'torque', 'raw-state']) {
    assert.equal(get(id).textContent, '不可用');
  }
  assert.match(get('fault').textContent, /已过期/);
  assert.deepEqual(calls.map(call => call.args.action), ['info', 'info']);
});

test('local diagnostic report has separate milestones and never sends an MCP action', async () => {
  const {get, calls, respond} = fixture();
  await respond(feedback);
  const diagnostic = {state: 'STOPPING', authority: 'release_pending', joint: 'elbow_Right',
    command_generated: true, measured_arrival: true, holding: false, released: false,
    non_target_joints: ['neckPitch'], feedback_sequence: 42, motor_state: 102};
  const file = get('diagnostic-file');
  file.files = [{size: 512, text: async () => JSON.stringify({
    schema: 'adam-jog-offline/1', steps: [diagnostic, {...diagnostic, state: 'IDLE', released: true}],
  })}];
  await file.listeners.change();
  assert.equal(get('diagnostic-result').hidden, false);
  assert.equal(get('diagnostic-state').textContent, 'STOPPING · release_pending');
  assert.equal(get('diagnostic-milestones').textContent, '是 / 是 / 否 / 否');
  assert.equal(get('diagnostic-anomalies').textContent, 'neckPitch');
  assert.match(get('diagnostic-fault').textContent, /tick 42.*state 102/);
  const step = get('diagnostic-step');
  step.value = '1';
  step.listeners.change();
  assert.equal(get('diagnostic-milestones').textContent, '是 / 是 / 否 / 是');
  file.files = [{size: 16, text: async () => '{}'}];
  await file.listeners.change();
  assert.equal(get('diagnostic-result').hidden, true);
  assert.match(get('diagnostic-status').textContent, /无法读取/);
  assert.deepEqual(calls.map(call => call.args.action), ['info']);
});

test('blocked real mode displays right arm feedback with no control requests', async () => {
  const {get, calls, respond} = fixture();
  get('side').value = 'left';
  await respond({...feedback, joints: {right_elbow: feedback.joints.left_elbow},
    mode: 'real_control', motion_available: false,
    motion_blocker: 'motion_disabled', control_state: 'BLOCKED',
    motion_readiness: {
      real_motion_enabled: false, sdk_adapter_initialized: false, motion_policy: 'incomplete',
      site_authorized: null, missing_parameters: ['motion_policy.max_step_rad'],
      incomplete_joint_limits: [24, 27],
    }});
  assert.match(get('mode').textContent, /REAL CONTROL/);
  assert.equal(get('motion-readiness').hidden, false);
  assert.match(get('motion-blocker').textContent, /开关已关闭/);
  assert.equal(get('real-motion-setting').textContent, '已关闭');
  assert.equal(get('sdk-adapter').textContent, '未初始化');
  assert.equal(get('policy-status').textContent, '未填写完整');
  assert.equal(get('site-authorization').textContent, '尚不可核验');
  assert.equal(get('live-feedback').textContent, 'LowState 新鲜');
  assert.equal(get('authority').textContent, '未验证');
  assert.match(get('missing-parameters').textContent, /max_step_rad.*#24、#27/);
  assert.equal(get('side-label').hidden, true);
  assert.equal(get('joint').value, 'right_elbow');
  assert.equal(get('actual').textContent, '25.00°');
  assert.equal(get('target').textContent, '—');
  for (const id of ['step-control', 'jog-controls', 'session-controls']) assert.equal(get(id).hidden, false);
  for (const id of ['step', 'prepare', 'minus', 'plus', 'stop']) assert.equal(get(id).disabled, true);
  get('prepare').listeners.click();
  get('plus').listeners.click();
  await get('stop').listeners.click();
  assert.deepEqual(calls.map(call => call.args.action), ['info']);
});

test('enabled real view uses the host session and displays measured arrival separately', async () => {
  const {get, calls, respond, poll} = fixture();
  const idle = {...feedback, joints: {right_elbow: feedback.joints.left_elbow},
    mode: 'real_control', motion_available: true, state: 'running',
    control_state: 'IDLE', step_range_deg: [0, 2], renew_after_ms: 200,
    motion_readiness: {real_motion_enabled: true, sdk_adapter_initialized: true,
      sdk_publisher_initialized: false, motion_policy: 'validated', site_authorized: true}};
  await respond(idle);
  assert.equal(get('step').value, '');
  assert.equal(get('prepare').disabled, false);
  assert.equal(get('step').disabled, false);
  assert.equal(get('stop').disabled, true);
  assert.equal(get('site-authorization').textContent, '现场许可有效');
  assert.match(get('sdk-adapter').textContent, /发布器尚未打开/);
  assert.equal(get('missing-parameters').hidden, true);
  const prepare = get('prepare').listeners.click();
  const ready = {...idle, control_state: 'READY', busy: true, control_authority: 'session_active'};
  await respond({...ready, session_id: 'session'});
  await prepare;
  get('step').valueAsNumber = 0.5;
  get('plus').listeners.click();
  const {action, joint, session_id, seq, delta_deg} = calls.at(-1).args;
  assert.deepEqual([action, joint, session_id, seq, delta_deg], ['jog', 'right_elbow', 'session', 1, 0.5]);
  await respond({...ready, control_state: 'MOVING', command_generated: true,
    joints: {right_elbow: {...feedback.joints.left_elbow, target_deg: 25.5}}});
  assert.equal(get('target').textContent, '25.50°');
  assert.match(get('arrival').textContent, /等待实测/);

  const pending = poll();
  await respond({...ready, motion_available: false, motion_blocker: 'site_authorization_pending',
    motion_readiness: {...ready.motion_readiness, site_authorized: false}});
  await pending;
  assert.equal(get('site-authorization').textContent, '当前实例未获有效许可');
  assert.equal(get('plus').disabled, true);
  assert.equal(get('stop').disabled, false);
  const stop = get('stop').listeners.click();
  assert.equal(calls.at(-1).args.action, 'stop');
  await respond({...ready, control_state: 'STOPPING', control_authority: 'release_pending'});
  await stop;
  assert.match(get('authority').textContent, /等待设备/);
});
