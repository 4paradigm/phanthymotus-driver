// node --test agibot/A3/tests/test_workbench_speed.js
// Exercise the page's own handlers with a local DOM stub and an in-memory workbench port.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const html = require('node:fs').readFileSync(__dirname + '/../skill_workbench/workbench.html', 'utf8');

async function openPage(imported = false, maxSpeed = 1.5) {
  const elements = {};
  const element = () => ({
    classList: {add(){}, remove(){}, toggle(){}}, options: [{}], value: '',
    get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); },
    append(){}, setAttribute(){}, replaceChildren(){}, focus(){document.activeElement = this;}, select(){},
    click(){if (!this.disabled) return this.onclick();},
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
  const recording = {filename:'current.json', duration_seconds: 5, min_speed_scale: 0.5, max_speed_scale: maxSpeed};
  const draft = {id: 'draft', recording};
  if (imported) draft.imported = {metadata: {name:'测试'}};
  const calls = [], info = {draft, busy: false, presentation:{manage_recordings:true}};
  const port = {
    postMessage({id, method, args}) {
      const reply = result => port.onmessage({data: {id, result: structuredClone(result)}});
      if (method === 'context') return reply({});
      calls.push(structuredClone(args));
      switch (args.action) {
        case 'info': return reply(info);
        case 'stop': return reply({});
        case 'name_recording': {
          if (port.nameError) return port.onmessage({data:{id, error:port.nameError}});
          const result = port.nameResult;
          if (port.deferName) { port.late = () => reply(result); return; }
          if (!result.conflict) Object.assign(recording, {filename:result.filename, name:result.name});
          return reply(result);
        }
        case 'inspect': {
          const inspected = {recording, start: {can_trial: !port.blocked}};
          if (port.deferInspect) { port.late = () => reply(inspected); return; }
          return reply(inspected);
        }
        case 'trial': {
          const speed = {requested_speed_scale: args.speed_scale, speed_scale: Math.min(recording.max_speed_scale, args.speed_scale)};
          if (args.execute === false) {
            if (port.deferTrial) { port.late = () => reply({...speed, preview_id: 'preview'}); return; }
            return reply({...speed, preview_id: 'preview'});
          }
          info.busy = !port.finished;
          draft.trial = {status:port.finished ? 'completed' : 'running', action_id:'trial-1'};
          return reply({...speed, status:'running', action_id:draft.trial.action_id});
        }
        default: throw Error('Unexpected action ' + args.action);
      }
    },
  };
  await window.message({source:parent, data:{protocol:'motus.workbench/1'}, ports:[port]});
  if (!imported) await elements['inspect-btn'].onclick();
  return {
    el:elements, info, port, calls, input, document, poll:() => poll(),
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

test('ordinary and imported trials can use the full 2x allowed by the recording', async () => {
  for (const imported of [false, true]) {
    const {el, calls, enter} = await openPage(imported, 2);
    enter('2');
    assert.doesNotMatch(el['speed-hint'].textContent, /调整为/);
    await el['trial-btn'].onclick();
    if (!imported) {
      assert.equal(el['confirm-speed'].textContent, '回放倍速 2×');
      el['confirm-control'].checked = true;
      el['confirm-control'].onchange();
      await el['confirm-go'].onclick();
    }
    const trials = calls.filter(x => x.action === 'trial');
    assert.deepEqual(trials.map(x => [x.execute, x.speed_scale]), [[false, 2], [true, 2]]);
  }
});

test('imported trial locks its speed until completion and only polls ordinary status', async () => {
  const {el, calls, input, info, enter, poll} = await openPage(true);
  enter('0.5');
  await el['trial-btn'].onclick();
  assert.deepEqual(calls.filter(x => x.action === 'trial').map(x => x.speed_scale), [0.5, 0.5]);
  assert.equal(el['apply-speed'], undefined);
  assert.equal(input.disabled, true);
  assert.equal(el['trial-speed'].hidden, true);
  assert.equal(el['trial-btn'].disabled, true);
  assert.equal(el['stop-btn'].disabled, false);
  const n = calls.length;
  await poll();
  assert.deepEqual(calls.slice(n), [{action:'info'}]);
  info.busy = false;
  info.draft.trial.status = 'completed';
  await poll();
  assert.equal(input.value, '1');
  assert.equal(input.disabled, false);
  assert.equal(el['trial-speed'].hidden, false);
  enter('0.75');
  await poll();
  assert.equal(input.value, '0.75');
});

test('a short trial completed between polls resets the next speed', async () => {
  const {el, port, input, enter} = await openPage(true);
  enter('1.25');
  port.finished = true;
  await el['trial-btn'].onclick();
  assert.equal(input.value, '1');
  assert.equal(input.disabled, false);
});

test('a failed recheck prevents preview and execution', async () => {
  const {el, port, calls} = await openPage(true);
  port.blocked = true;
  await el['trial-btn'].onclick();
  assert.equal(calls.filter(x => x.action === 'trial').length, 0);
  assert.equal(el['trial-btn'].disabled, true);
});

test('stop during a fresh check discards the late result', async () => {
  const {el, port, calls} = await openPage(true);
  port.deferInspect = true;
  const trial = el['trial-btn'].onclick();
  await new Promise(resolve => setImmediate(resolve));
  await el['stop-btn'].onclick();
  port.late();
  await trial;
  assert.equal(calls.filter(x => x.action === 'trial').length, 0);
  assert.equal(el['trial-btn'].disabled, true);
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

const conflict = {
  conflict:true, executed:false, name:'抬手', filename:'old.json',
  preview_id:'replace-old', duration_seconds:3.5, frames:350,
};
const nameCalls = page => page.calls.filter(x => x.action === 'name_recording');
function submitName(page, result=conflict) {
  page.port.nameResult = result;
  page.el['rename-recording-btn'].click();
  page.el['recording-name'].value = result.name;
  return page.el['recording-name-save'].click();
}

test('a duplicate offers a new name without carrying the overwrite token into the next request', async () => {
  const page = await openPage();
  const {el, port, document} = page;
  await submitName(page);
  assert.equal(el['recording-name-dialog'].hidden, false);
  assert.match(el['recording-name-title'].textContent, /同名.*抬手/);
  assert.match(el['recording-original-file'].textContent, /old\.json.*3\.50 秒.*350 帧/);
  assert.match(el['recording-name-warning'].textContent, /不可撤销/);
  assert.equal(document.activeElement, el['recording-name-change']);
  el['recording-name-change'].click();
  assert.equal(document.activeElement, el['recording-name']);
  assert.equal(el['recording-name'].value, '抬手');
  assert.equal(el['recording-name-overwrite'].hidden, true);
  await el['recording-name-overwrite'].onclick();
  el['recording-name'].value = '抬手 2';
  port.nameResult = {filename:'new.json', name:'抬手 2'};
  await el['recording-name-save'].click();
  assert.deepEqual(nameCalls(page), ['抬手', '抬手 2'].map(name => ({action:'name_recording', draft_id:'draft', name})));
  assert.equal(el['recording-name-dialog'].hidden, true);
  assert.equal(el['recording-title'].textContent, '抬手 2');
});

test('only the explicit overwrite button confirms the original duplicate preview once', async () => {
  const page = await openPage();
  const {el, port, poll} = page;
  await submitName(page);
  await poll();
  el['recording-name'].onkeydown({key:'Enter'});
  let prevented = false;
  el['recording-name-overwrite'].onkeydown({key:'Enter', preventDefault(){ prevented = true; }});
  assert.equal(prevented, true);
  await el['recording-name-save'].onclick();
  assert.equal(nameCalls(page).length, 1);
  assert.equal(el['recording-name-overwrite'].hidden, false);
  port.nameResult = {filename:'old.json', name:'抬手', overwritten:true};
  const save = el['recording-name-overwrite'].click();
  await el['recording-name-overwrite'].click();
  await save;
  assert.deepEqual(nameCalls(page).slice(1), [{
    action:'name_recording', draft_id:'draft', name:'抬手', execute:true, preview_id:'replace-old',
  }]);
  assert.equal(el['recording-name-dialog'].hidden, true);
  assert.equal(el['recording-title'].textContent, '抬手');
});

test('protected recordings allow only renaming or cancellation', async () => {
  const page = await openPage();
  const {el} = page;
  await submitName(page);
  el['recording-name-cancel'].click();
  const reason = '已有技能引用这段录制。';
  await submitName(page, {conflict:true, executed:false, name:'抬手', reason});
  assert.equal(el['recording-name-warning'].textContent, reason);
  assert.equal(el['recording-name-overwrite'].hidden, true);
  assert.equal(el['recording-name-change'].hidden, false);
  await el['recording-name-overwrite'].onclick();
  el['recording-name-cancel'].click();
  assert.equal(el['recording-name-dialog'].hidden, true);
  assert.deepEqual(nameCalls(page).map(x => x.execute), [undefined, undefined]);
});

test('an expired overwrite returns to the name input and cannot resend the old confirmation', async () => {
  const page = await openPage();
  const {el, port} = page;
  await submitName(page);
  port.nameError = '覆盖确认已失效，请重新输入录制名称。';
  await el['recording-name-overwrite'].click();
  assert.equal(el['recording-name-error'].textContent, port.nameError);
  assert.equal(el['recording-name-field'].hidden, false);
  assert.equal(el['recording-name-overwrite'].hidden, true);
  await el['recording-name-overwrite'].onclick();
  assert.deepEqual(nameCalls(page).map(x => x.execute), [undefined, true]);
});

test('a stopped request, changed name or new draft cannot reuse a duplicate preview', async () => {
  const page = await openPage();
  const {el, info, port, poll} = page;
  port.deferName = true;
  const pending = submitName(page);
  await el['stop-btn'].click();
  port.late();
  await pending;
  assert.equal(el['recording-name-dialog'].hidden, true);
  port.deferName = false;
  await submitName(page);
  el['recording-name'].value = '不同动作';
  await el['recording-name-overwrite'].click();
  assert.equal(el['recording-name-overwrite'].hidden, true);
  await submitName(page);
  info.draft.id = 'other';
  await poll();
  assert.equal(el['recording-name-dialog'].hidden, true);
  await el['recording-name-overwrite'].onclick();
  assert.deepEqual(nameCalls(page).map(x => x.execute), [undefined, undefined, undefined]);
});
