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
  const groups = {'[data-dry-run]': [], '[data-real-feedback]': []};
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
