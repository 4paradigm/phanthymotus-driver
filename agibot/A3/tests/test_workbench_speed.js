// node --test agibot/A3/tests/test_workbench_speed.js
// Exercise the page's own handlers with a local DOM stub and an in-memory workbench port.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const html = require('node:fs').readFileSync(__dirname + '/../skill_workbench/workbench.html', 'utf8');

async function openPage(imported = false) {
  const elements = {};
  const element = () => ({
    classList: {add(){}, remove(){}, toggle(){}}, options: [{}], value: '',
    get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); },
    append(){}, setAttribute(){}, replaceChildren(){}, focus(){},
  });
  for (const [tag, id] of html.matchAll(/<[^<>]*\bid="([^"]+)"[^<>]*>/g)) {
    elements[id] = Object.assign(element(), {value: tag.match(/\bvalue="([^"]*)"/)?.[1] || '', hidden: tag.includes(' hidden')});
  }
  const input = elements['speed-scale'];
  const document = {
    getElementById: id => elements[id], querySelectorAll: () => [], querySelector: element,
    createElementNS: element, addEventListener(){},
  };
  const parent = {}, window = {addEventListener(name, fn){ this[name] = fn; }};
  let poll;
  require('node:vm').runInNewContext(html.match(/<script>([\s\S]*?)<\/script>/)[1], {
    parent, window, document, clearTimeout(){}, setTimeout(fn, ms){ if (ms === 1000) poll = fn; },
  });
  const recording = {duration_seconds: 5, min_speed_scale: 0.5, max_speed_scale: 1.5};
  const draft = {id: 'draft', recording};
  if (imported) draft.imported = {metadata: {name:'测试'}};
  const calls = [], info = {draft, busy: false};
  let speed;
  const port = {
    postMessage({id, method, args}) {
      const reply = result => port.onmessage({data: {id, result: structuredClone(result)}});
      if (method === 'context') return reply({});
      calls.push(structuredClone(args));
      switch (args.action) {
        case 'info': return reply(info);
        case 'stop': return reply({});
        case 'inspect': return reply({recording, start: {can_trial: true}});
        case 'trial':
        case 'set_speed':
          speed = {requested_speed_scale: args.speed_scale, speed_scale: Math.min(1.5, args.speed_scale)};
          if (args.execute === false) {
            if (port.deferTrial) { port.late = () => reply({...speed, preview_id: 'preview'}); return; }
            return reply({...speed, preview_id: 'preview'});
          }
          info.busy = true;
          draft.trial = {status:'running', action_id:'trial-1'};
          return reply({...speed, ...draft.trial, active:true, current_speed_scale:1});
        case 'speed_info':
          if (port.defer) { port.late = reply; port.defer = false; return; }
          return reply({...speed, ...draft.trial, active:true, current_speed_scale:1.125});
        default: throw Error('Unexpected action ' + args.action);
      }
    },
  };
  await window.message({source:parent, data:{protocol:'motus.workbench/1'}, ports:[port]});
  if (!imported) await elements['inspect-btn'].onclick();
  return {
    el:elements, info, port, calls, input, poll:() => poll(),
    enter(value) {input.value = value; input.oninput();},
  };
}

test('trial validates the input and sends the original speed for preview and confirmation', async () => {
  const {el, calls, input, enter, poll} = await openPage();
  assert.equal(input.value, '1');
  for (const invalid of ['', '0.49', '2.01']) {
    enter(invalid);
    assert.equal(el['trial-btn'].disabled, true);
  }
  enter('2');
  await poll();
  assert.equal(input.value, '2');
  assert.match(el['speed-hint'].textContent, /1\.5×/);
  await el['trial-btn'].onclick();
  assert.match(el['confirm-speed'].textContent, /2×.*1\.5×/);
  assert.equal(input.disabled, true);
  input.value = '1'; // The confirmation must still use the exact preview request.
  el['confirm-control'].checked = true;
  el['confirm-control'].onchange();
  await el['confirm-go'].onclick();
  const trials = calls.filter(x => x.action === 'trial');
  assert.deepEqual(trials.map(x => [x.execute, x.speed_scale]), [[false, 2], [true, 2]]);
  assert.equal(trials[1].preview_id, 'preview');
});

test('imported trial uses the chosen speed and only updates the current running action', async () => {
  const {el, calls, input, info, port, enter, poll} = await openPage(true);
  enter('0.5');
  await el['trial-btn'].onclick();
  assert.deepEqual(calls.filter(x => x.action === 'trial').map(x => x.speed_scale), [0.5, 0.5]);
  enter('1.25');
  await poll();
  assert.equal(input.value, '1.25');
  assert.equal(el['apply-speed'].disabled, false);
  assert.equal(calls.some(x => x.action === 'set_speed'), false);
  port.defer = true;
  await poll();
  await el['apply-speed'].onclick();
  assert.deepEqual(calls.filter(x => x.action === 'set_speed'), [
    {action:'set_speed', action_id:'trial-1', speed_scale:1.25},
  ]);
  port.late({active:true, action_id:'trial-1', current_speed_scale:0.5, speed_scale:0.5});
  await new Promise(resolve => setImmediate(resolve));
  assert.match(el['speed-status'].textContent, /当前 1\.125×.*目标 1\.25×/);
  assert.equal(el['stop-btn'].disabled, false);
  enter('1.75'); // Unsaved changes must not carry over to another trial.
  info.busy = false;
  info.draft.trial.status = 'completed';
  const n = calls.length;
  await poll();
  assert.equal(input.value, '1');
  assert.equal(el['apply-speed'].hidden, true);
  assert.equal(calls.slice(n).some(x => x.action === 'speed_info'), false);
  enter('0.75');
  await poll();
  assert.equal(input.value, '0.75');
});

test('stop during an imported preview prevents a late reply from starting replay', async () => {
  const {el, port, calls} = await openPage(true);
  port.deferTrial = true;
  const trial = el['trial-btn'].onclick();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(el['stop-btn'].disabled, false);
  await el['stop-btn'].onclick();
  port.late();
  await trial;
  assert.equal(calls.filter(x => x.action === 'stop').length, 1);
  assert.deepEqual(calls.filter(x => x.action === 'trial').map(x => x.execute), [false]);
});
