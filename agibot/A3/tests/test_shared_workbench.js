// node --test agibot/A3/tests/test_shared_workbench.js
// Exercise the shared page through its message port. No SDK or network.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const html = require('node:fs').readFileSync(
  path.resolve(__dirname, '../../../common/skill_workbench/workbench.html'), 'utf8');

async function importedDraft({manage, persistent}) {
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
  const info = {draft, busy:false, presentation:{manage_recordings:manage, trial_speed:manage},
                execution_policy:{supported:persistent}};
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

for (const [model, manage, persistent] of [['A3',true,false], ['G1',false,true]]) {
  test(model + ' preserves trial speed, recording controls and execution policy', async () => {
    const {el, calls} = await importedDraft({manage, persistent});
    assert.equal(el['trial-speed'].hidden, !manage);
    assert.equal(el['delete-recording-btn'].hidden, !manage);
    assert.equal(el['save-auto-row'].hidden, !persistent);
    assert.equal(el['import-auto-row'].hidden, !persistent);
    assert.equal(el['trial-btn'].disabled, false);
    el['speed-scale'].value = '2';
    await el['trial-btn'].onclick();
    const trial = calls.filter(c => c.args?.action === 'trial').map(c => c.args);
    assert.deepEqual(trial.map(a => a.execute), [false, true]);
    assert.equal(trial[1].preview_id, 'token');
    for (const args of trial) assert.equal(args.speed_scale, manage ? 2 : undefined);
    assert.equal(el['import-enable-btn'].disabled, false);
    el['import-auto-execute'].onchange({target:{checked:true}});
    await el['import-enable-btn'].onclick();
    const save = calls.find(c => c.method === 'save').args;
    assert.equal(save.auto_execute, persistent ? true : undefined);
    assert.equal(save.effect_confirmed, true);
  });
}
