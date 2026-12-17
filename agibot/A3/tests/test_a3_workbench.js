// node --test agibot/A3/tests/test_a3_workbench.js
// Exercise the A3 page through its message port. No SDK or network.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const html = require('node:fs').readFileSync(
  path.resolve(__dirname, '../skill_workbench/workbench.html'), 'utf8');

async function importedDraft() {
  const elements = {};
  const element = () => ({
    classList: {add(){}, remove(){}, toggle(){}}, options: [{}], value: '',
    get valueAsNumber() { return Number(this.value); },
    append(){}, focus(){}, setAttribute(){}, replaceChildren(){},
  });
  for (const [tag, id] of html.matchAll(/<[^<>]*\bid="([^"]+)"[^<>]*>/g)) {
    elements[id] = Object.assign(element(), {
      value: tag.match(/\bvalue="([^"]*)"/)?.[1] || '', hidden: tag.includes(' hidden'),
    });
  }
  const document = {
    getElementById: id => elements[id], querySelectorAll: () => [], querySelector: element,
    createElementNS: element, addEventListener(){},
  };
  const parent = {}, window = {scrollTo(){}, addEventListener(name, fn){ this[name] = fn; }};
  require('node:vm').runInNewContext(html.match(/<script>([\s\S]*?)<\/script>/)[1], {
    parent, window, document, clearTimeout(){}, setTimeout(){},
  });
  const recording = {filename:'file', duration_seconds:1};
  const draft = {id:'draft', recording, imported:{metadata:{name:'技能',conditions:'路径畅通'}}};
  const info = {draft, busy:false, presentation:{manage_recordings:true},
                execution_policy:{supported:false}};
  const calls = [];
  const port = {postMessage({id, method, args}) {
    calls.push({method, args});
    let result = {};
    if (args?.action === 'info') result = info;
    if (args?.action === 'inspect') result = {recording, start:{can_trial:true}};
    if (args?.action === 'trial') {
      result = {preview_id:'token', requested_speed_scale:args.speed_scale, speed_scale:args.speed_scale};
      if (args.execute) draft.trial = {action_id:'trial', status:'completed'};
    }
    port.onmessage({data:{id, result:structuredClone(result)}});
  }};
  await window.message({source:parent, data:{protocol:'motus.workbench/1'}, ports:[port]});
  return {el:elements, calls};
}

test('A3 confirms imported trials at the selected speed and saves without auto-execution', async () => {
  const {el, calls} = await importedDraft();
  assert.equal(el['trial-speed'].hidden, false);
  assert.equal(el['delete-recording-btn'].hidden, false);
  assert.equal(el['import-auto-execute'], undefined);
  assert.equal(el['trial-btn'].disabled, false);
  el['speed-scale'].value = '2';
  await el['trial-btn'].onclick();
  const trial = calls.filter(c => c.args?.action === 'trial').map(c => c.args);
  assert.deepEqual(trial.map(a => a.execute), [false, true]);
  assert.equal(trial[1].preview_id, 'token');
  assert.equal(trial[1].take_control, true);
  assert.equal(trial[1].workspace_clear, true);
  for (const args of trial) assert.equal(args.speed_scale, 2);
  assert.equal(el['import-enable-btn'].disabled, false);
  await el['import-enable-btn'].onclick();
  const save = calls.find(c => c.method === 'save').args;
  assert.equal(save.auto_execute, undefined);
  assert.equal(save.effect_confirmed, true);
});
