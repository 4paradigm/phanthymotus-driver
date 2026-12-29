// Run the actual inline script against a fixture MessagePort. No device I/O.
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const test = require.main === module ? require('node:test').test : () => {};
const vm = require('node:vm');
const html = readFileSync(join(__dirname, 'arm_jog_workbench.html'), 'utf8');
const script = html.split('<script>')[1].split('</script>')[0];
const flush = () => new Promise(resolve => setImmediate(resolve));

module.exports = {fixture};
function fixture(source = script) {
  const elements = new Map();
  for (const [, id] of html.matchAll(/\bid="([^"]+)"/g)) {
    elements.set(id, {addEventListener(type, callback) { this[type] = callback; }});
  }
  const get = id => elements.get(id);
  const parent = {}, events = {}, calls = [], timers = new Map();
  let poll, now = 0;
  const document = {
    getElementById: get, hidden: false,
    addEventListener(type, callback) { events[type] = callback; },
  };
  vm.runInNewContext(source, {
    document, parent, window: {addEventListener(type, callback) { events[type] = callback; }},
    performance: {now: () => now},
    setInterval(callback) { poll = callback; },
    setTimeout(callback, ms) { timers.set(callback, ms); return callback; },
    clearTimeout(callback) { timers.delete(callback); },
  });
  const port = {postMessage: request => calls.push(request)};
  events.message({source: parent, data: {protocol: 'motus.workbench/1'}, ports: [port]});
  async function respond(result, request = calls.at(-1)) {
    port.onmessage({data: {id: request.id, result}});
    await flush();
  }
  async function advance(ms) {
    now += ms;
    for (const [callback, delay] of [...timers]) {
      if (delay <= ms) { timers.delete(callback); callback(); }
      else timers.set(callback, delay - ms);
    }
    await flush();
  }
  return {get, calls, poll, respond, advance, events, document,
    actions: () => calls.map(request => request.args.action)};
}

const joints = measured_deg => ({right_elbow: {index: 27, measured_deg, target_deg: -10, limits_deg: [-100, 10]}});
const idle = {
  success: true, mode: 'real_control', state: 'running', feedback_fresh: true,
  control_state: 'IDLE', motion_available: true, busy: false, joints: joints(-11),
  step_range_deg: [0, 2], renew_after_ms: 200,
};
const ready = {...idle, busy: true, control_state: 'READY', initial_hold_pending: false};
const prepared = {...ready, session_id: 'session'};
const moving = {...ready, control_state: 'MOVING', command_generated: true, measured_arrival: false};
const holding = {...moving, control_state: 'HOLDING', measured_arrival: true, joints: joints(-10.07)};
const stopping = {...moving, control_state: 'STOPPING', control_authority: 'release_pending'};

test('only three buttons and no manual fields, simulated values never appear as measurements', async () => {
  assert.equal(html.match(/<button\b/g).length, 3);
  assert.doesNotMatch(html, /<(?:input|select|textarea|details)\b/);
  for (const [overrides, expected] of [
    [{mode: 'dry_run'}, '—'],
    [{mode: 'real_read_only'}, '-11.00°'],
    [{motion_available: false, motion_blocker: 'site_authorization_pending'}, '-11.00°'],
    [{joints: {left_elbow: {measured_deg: 90}}}, '—'],
    [{feedback_fresh: false}, '—'],
    [{joints: joints(NaN)}, '—'],
    [{step_range_deg: [0, 0.5]}, '-11.00°'],
    [{...holding}, '-10.07°'],
  ]) {
    const f = fixture();
    await f.respond({...idle, ...overrides});
    assert.equal(f.get('actual').textContent, expected);
    for (const id of ['minus', 'plus']) {
      assert.equal(f.get(id).disabled, true);
      await f.get(id).click();
    }
    assert.deepEqual(f.actions(), ['info']);
  }
});

test('a direction outside the site limits never starts a control session', async () => {
  const f = fixture();
  await f.respond({...idle, joints: joints(9.1)});
  assert.equal(f.get('plus').disabled, true);
  assert.equal(f.get('minus').disabled, false);
  await f.get('plus').click();
  assert.deepEqual(f.actions(), ['info']);
});

test('one click waits for initial hold, sends one jog and waits for measured arrival', async () => {
  const {get, calls, actions, poll, respond, advance} = fixture();
  await respond(idle);
  get('plus').click();
  get('plus').click();
  assert.equal(get('stop').disabled, false);
  await respond({...prepared, initial_hold_pending: true});
  assert.deepEqual(actions(), ['info', 'prepare']);
  await advance(40);
  await respond(ready);
  assert.deepEqual(actions(), ['info', 'prepare', 'info', 'jog']);
  assert.deepEqual({...calls.at(-1).args},
    {action: 'jog', joint: 'right_elbow', delta_deg: 1, session_id: 'session', seq: 1});
  await respond(moving);
  assert.equal(get('actual').textContent, '-11.00°');
  assert.equal(get('minus').disabled, true);
  get('minus').click();
  assert.equal(calls.length, 4);
  poll();
  await respond({...moving, joints: joints(-10.15)});
  assert.equal(get('actual').textContent, '-10.15°');
  assert.equal(get('plus').disabled, true);
  await advance(200);
  poll();
  await respond(holding);
  assert.equal(calls.at(-1).args.action, 'renew');
  await respond(holding);
  assert.equal(get('actual').textContent, '-10.07°');
  assert.equal(get('status').textContent, '实测到位');
  get('minus').click();
  assert.deepEqual({...calls.at(-1).args},
    {action: 'jog', joint: 'right_elbow', delta_deg: -1, session_id: 'session', seq: 3});
  await respond(moving);
  get('stop').click();
  assert.deepEqual({...calls.at(-1).args}, {action: 'stop', session_id: 'session'});
  await respond(stopping);
  assert.equal(get('plus').disabled, true);
  assert.match(get('status').textContent, /正在停止/);
});

test('stop, hiding the page or timeout cancels a late prepare without any jog', async () => {
  for (const event of ['stop', 'hide', 'timeout']) {
    const f = fixture();
    await f.respond(idle);
    f.get('plus').click();
    if (event === 'stop') f.get('stop').click();
    if (event === 'hide') { f.document.hidden = true; f.events.visibilitychange(); }
    if (event === 'timeout') await f.advance(1400);
    await f.respond(prepared);
    assert.deepEqual(f.actions(), ['info', 'prepare', 'stop']);
    await f.respond(stopping);
    assert.equal(f.get('plus').disabled, true);
  }
});

test('stop interrupts initial hold and in-flight jog, late replies cannot restart motion', async () => {
  for (const waiting of [true, false]) {
    const f = fixture();
    await f.respond(idle);
    f.get('plus').click();
    await f.respond({...prepared, initial_hold_pending: waiting});
    if (waiting) await f.advance(40);
    const pending = f.calls.at(-1);
    f.get('stop').click();
    assert.equal(f.calls.at(-1).args.action, 'stop');
    await f.respond(stopping);
    await f.respond(waiting ? ready : moving, pending);
    await f.advance(500);
    assert.equal(f.actions().filter(action => action === 'jog').length, waiting ? 0 : 1);
    assert.equal(f.get('minus').disabled, true);
    assert.match(f.get('status').textContent, /正在停止/);
  }
});

test('permission or feedback loss during initial hold stops the session', async () => {
  for (const changes of [{motion_available: false}, {feedback_fresh: false}]) {
    const f = fixture();
    await f.respond(idle);
    f.get('minus').click();
    await f.respond({...prepared, initial_hold_pending: true});
    await f.advance(40);
    await f.respond({...ready, ...changes});
    assert.deepEqual(f.actions(), ['info', 'prepare', 'info', 'stop']);
    await f.respond({...stopping, ...changes});
    if (changes.feedback_fresh === false) assert.equal(f.get('actual').textContent, '—');
  }
});

test('feedback loss during motion hides the angle and stops without retrying the step', async () => {
  const f = fixture();
  await f.respond(idle);
  f.get('plus').click();
  await f.respond(prepared);
  await f.respond(moving);
  f.poll();
  await f.respond({...moving, feedback_fresh: false, feedback_error: 'feedback_stale'});
  assert.equal(f.get('actual').textContent, '—');
  assert.equal(f.get('plus').disabled, true);
  assert.deepEqual(f.actions(), ['info', 'prepare', 'jog', 'info', 'stop']);
  await f.respond({...stopping, feedback_fresh: false});
  f.poll();
  await f.respond({...idle, motion_available: false, control_released: true});
  assert.equal(f.get('actual').textContent, '-11.00°');
  assert.equal(f.get('plus').disabled, true);
  assert.equal(f.actions().filter(action => action === 'jog').length, 1);
});

test('a live stream can appear, drop and recover with no connect button or motion calls', async () => {
  const f = fixture();
  const reading = {...idle, mode: 'real_read_only', control_state: 'READ_ONLY'};
  await f.respond({...reading, feedback_fresh: false, feedback_error: 'feedback_missing'});
  assert.equal(f.get('actual').textContent, '—');
  f.poll();
  await f.respond(reading);
  assert.equal(f.get('actual').textContent, '-11.00°');
  assert.match(f.get('status').textContent, /只读/);
  f.poll();
  await f.respond({...reading, feedback_fresh: false, feedback_error: 'feedback_stale'});
  assert.equal(f.get('actual').textContent, '—');
  f.poll();
  await f.respond({...reading, joints: joints(-12.38)});
  assert.equal(f.get('actual').textContent, '-12.38°');
  assert.deepEqual(f.actions(), ['info', 'info', 'info', 'info']);
});
