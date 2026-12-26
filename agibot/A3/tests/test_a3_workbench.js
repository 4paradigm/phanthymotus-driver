// node --test agibot/A3/tests/test_a3_workbench.js
// Exercise the shared page through its message port. No SDK or network.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const html = require('node:fs').readFileSync(
  path.resolve(__dirname, '../../../common/skill_workbench/workbench.html'), 'utf8');

const a3 = {session_start:'controller', manage_recordings:true, trial_speed:true};
const metadata = {name:'技能', conditions:'路径畅通'};

async function workbench(presentation, {imported=false, automatic=false}={}) {
  const elements = {};
  const element = () => ({
    classList: {add(){}, remove(){}, toggle(){}}, options: [{}], value: '', dataset:{},
    get valueAsNumber() { return Number(this.value); },
    append(){}, focus(){}, select(){}, setAttribute(){}, replaceChildren(...items){ this.options=items; },
  });
  for (const [tag, id] of html.matchAll(/<[^<>]*\bid="([^"]+)"[^<>]*>/g)) {
    elements[id] = Object.assign(element(), {
      value: tag.match(/\bvalue="([^"]*)"/)?.[1] || '', hidden: tag.includes(' hidden'),
    });
  }
  const document = {
    getElementById: id => elements[id], querySelectorAll: () => [], querySelector: element,
    createElementNS: element, createElement: element, createTextNode: String, addEventListener(){},
  };
  const parent = {}, window = {scrollTo(){}, addEventListener(name, fn){ this[name] = fn; }};
  let poll;
  require('node:vm').runInNewContext(html.match(/<script>([\s\S]*?)<\/script>/)[1], {
    parent, window, document, clearTimeout(){}, setTimeout(fn, ms){ if (ms===1000) poll=fn; },
    Option: class { constructor(text, value){ Object.assign(this, {text, value}); } },
  });
  const recording = {filename:'clip.json', duration_seconds:1, complete:true};
  const info = {draft:imported ? {id:'imported', recording, imported:{metadata}} : {},
                busy:false, can_record:true, presentation, execution_policy:{supported:automatic}};
  let sequence = 0;
  function respond(method, args) {
    if (method==='context') return {};
    if (method==='save') {
      info.saved = {name:args.name, conditions:args.conditions};
      return {asset_id:info.draft.id};
    }
    const draft = info.draft;
    switch (args.action) {
      case 'info': return info;
      case 'check': return {ready:true, checks:[{id:'feedback', label:'反馈', ok:true}]};
      case 'new':
        info.saved = null;
        info.draft = {id:'draft-'+(++sequence)};
        return info.draft;
      case 'record':
        draft.teleop_id = 'session';
        info.recording = {recording:true};
        return {};
      case 'finish':
        info.recording = draft.recording = {...recording};
        info.recordings = [draft.recording];
        return draft.recording;
      case 'name_recording':
        return Object.assign(draft.recording, {name:args.name, filename:args.name+'-clip.json'});
      case 'inspect': return {recording:draft.recording, start:{can_trial:true}};
      case 'begin': return {preview_id:'begin-token'};
      case 'trial':
        if (args.execute) draft.trial = {action_id:'trial', status:'completed'};
        // A recording can cap the actual speed below the requested speed.
        if (args.speed_scale===undefined) return {preview_id:'token'};
        return {preview_id:'token', requested_speed_scale:args.speed_scale, speed_scale:Math.min(1.5, args.speed_scale)};
      default: throw new Error('Unexpected action: '+args.action);
    }
  }
  const calls = [];
  let failInfo = false;
  const port = {postMessage({id, method, args}) {
    calls.push(structuredClone({method, args}));
    if (args.action==='info' && failInfo) {
      failInfo = false;
      return port.onmessage({data:{id, error:'Failed to fetch'}});
    }
    const result = respond(method, args);
    port.onmessage({data:{id, result:structuredClone(result)}});
  }};
  await window.message({source:parent, data:{protocol:'motus.workbench/1'}, ports:[port]});
  const sent = action => calls.filter(c => (c.method==='call' ? c.args.action : c.method)===action).map(c => c.args);
  async function click(id) {
    assert.ok(!elements[id].hidden && !elements[id].disabled, id+' unavailable');
    await elements[id].onclick();
    assert.ok(elements.error.hidden, elements.error.textContent);
  }
  function check(id) {
    assert.ok(!elements[id].disabled, id+' disabled');
    elements[id].checked = true;
    elements[id].onchange({target:elements[id]});
  }
  return {el:elements, sent, click, check, info, poll:()=>poll(), failNextInfo:()=>{failInfo=true;}};
}

function assertTrial(sent, draft_id, speed_scale) {
  const args = {action:'trial', draft_id};
  if (speed_scale!==undefined) args.speed_scale = speed_scale;
  assert.deepEqual(sent('trial'), [{...args, execute:false},
    {...args, execute:true, preview_id:'token', workspace_clear:true, take_control:true}]);
}

for (const [model, presentation, automatic] of [
  ['A3', a3, false], ['G1', {session_start:'controller'}, true], ['Kuavo', {session_start:'controller'}, false],
]) {
  const managed = presentation.manage_recordings===true;
  const speed = presentation.trial_speed===true;

  if (!managed) test(model+' can record again after reopening a saved draft', async () => {
    const {el, info, sent, click, poll} = await workbench(presentation, {automatic});
    info.draft = {id:'saved', recording:{filename:'saved.json', duration_seconds:1},
                  trial:{status:'completed', action_id:'old'}};
    info.saved = metadata;
    await poll();
    assert.equal(el.save.hidden, false);
    await click('back-btn');
    await poll();
    assert.equal(el.review.hidden, false);
    assert.equal(el['trial-btn'].disabled, true);
    await click('again-btn');
    assert.deepEqual(sent('new'), [{action:'new'}]);
    assert.equal(el.prepare.hidden, false);
    for (const id of ['check-btn','next-btn','record-btn']) await click(id);
    assert.deepEqual(sent('record'), [{action:'record', draft_id:'draft-1'}]);
  });

  test(model+' imported draft needs a local trial and preserves its execution policy', async () => {
    const {el, sent, click, check} = await workbench(presentation, {imported:true, automatic});
    assert.equal(el['import-enable-btn'].disabled, true);
    for (const id of ['import-auto-row','import-auto-hint','save-auto-row']) assert.equal(el[id].hidden, !automatic);
    assert.equal(el['import-auto-execute'].checked, false);
    if (automatic) check('import-auto-execute');
    if (speed) el['speed-scale'].value = '2';
    await click('trial-btn');
    assertTrial(sent, 'imported', speed ? 2 : undefined);
    await click('import-enable-btn');
    assert.deepEqual(sent('save'), [{draft_id:'imported', effect_confirmed:true, ...metadata,
      ...(automatic ? {auto_execute:true} : {})}]);
    assert.equal(el['saved-asset-id'].value, 'imported');
  });

  test(model+' recording, preview, confirmed playback and save', async () => {
    const {el, sent, click, check, poll} = await workbench(presentation, {automatic});
    for (const id of ['check-btn','next-btn','record-btn','finish-btn']) await click(id);
    assert.equal(el['begin-btn'].hidden, true);
    assert.equal(el.review.hidden, false);
    assert.equal(el['trial-speed'].hidden, !speed);
    for (const id of ['recording-name-dialog','delete-recording-btn','rename-recording-btn'])
      assert.equal(el[id].hidden, !managed, id);
    if (managed) {
      await click('recording-name-cancel');
      await click('rename-recording-btn');
      el['recording-name'].value = '抬右臂';
      await click('recording-name-save');
      assert.equal(el['recording-name-dialog'].hidden, true);
      assert.equal(el['recording-title'].textContent, '抬右臂');
    }
    assert.equal(sent('name_recording').length, managed ? 1 : 0);
    assert.deepEqual(sent('delete_recording'), []);
    await click('trial-btn');
    assert.deepEqual(sent('trial').map(a => a.execute), [false]);
    assert.equal(el.confirm.hidden, false);
    assert.equal(el['confirm-speed'].hidden, !speed);
    assert.equal(el['confirm-go'].disabled, true);
    check('confirm-control');
    await poll();
    assert.equal(el.confirm.hidden, false);
    await click('confirm-go');
    assertTrial(sent, 'draft-1', speed ? 1 : undefined);
    assert.equal(el['to-save-btn'].disabled, true);
    check('effect');
    await click('to-save-btn');
    el['skill-name'].value = metadata.name;
    el['skill-conditions'].value = metadata.conditions;
    if (automatic) check('save-auto-execute');
    await click('save-btn');
    assert.deepEqual(sent('save'), [{draft_id:'draft-1', effect_confirmed:true, ...metadata,
      ...(automatic ? {auto_execute:true} : {})}]);
    assert.equal(el['confirmation-result'].hidden, false);
    assert.equal(el['saved-asset-id'].value, 'draft-1');
    assert.equal(el['recording-file'].hidden, !managed);
    assert.equal(el['new-skill-btn'].hidden, !managed);
    if (managed) {
      assert.equal(el['recording-filename'].textContent, '抬右臂-clip.json');
      await click('back-btn');
      await poll();
      assert.equal(el.review.hidden, false);
      assert.equal(el['again-btn'].hidden, true);
      await click('to-save-btn');
      await click('new-skill-btn');
      assert.equal(el.prepare.hidden, false);
      assert.equal(el['recording-file'].hidden, true);
      for (const id of ['check-btn','next-btn','record-btn']) await click(id);
      assert.deepEqual(sent('record').map(a=>a.draft_id), ['draft-1','draft-2']);
    }
  });
}

test('A3 discards pending confirmation after a failed poll or a change of control', async () => {
  const {el, sent, click, check, info, poll, failNextInfo} = await workbench(a3);
  for (const id of ['check-btn','next-btn','record-btn','finish-btn','recording-name-cancel']) await click(id);
  for (const invalidate of [failNextInfo, ()=>{info.busy=true;}, ()=>{info.session_id='new';},
                            ()=>{info.mapping_epoch=2;}, ()=>{info.draft.trial={action_id:'other', status:'completed'};}]) {
    await click('trial-btn');
    assert.equal(el['confirm-control'].checked, false);
    check('confirm-control');
    invalidate();
    await poll();
    assert.equal(el.confirm.hidden, true);
    assert.equal(el['confirm-go'].disabled, true);
    assert.equal(el['confirm-control'].checked, false);
    info.busy=false;
    await poll();
    assert.equal(el.confirm.hidden, true);
    await el['confirm-go'].onclick(); // A queued click must not resurrect the old preview.
    assert.ok(sent('trial').every(args=>!args.execute));
  }
  await click('trial-btn');
  check('confirm-control');
  await click('confirm-go');
  assert.equal(sent('trial').filter(args=>args.execute).length, 1);
  assert.equal(sent('stop').length, 0);
});

test('default workbench requires confirmation before starting teleop', async () => {
  const {el, sent, click, check} = await workbench({});
  for (const id of ['check-btn','next-btn','begin-btn']) await click(id);
  assert.deepEqual(sent('begin'), [{action:'begin', draft_id:'draft-1', execute:false}]);
  assert.equal(el.confirm.hidden, false);
  assert.equal(el['confirm-go'].disabled, true);
  check('confirm-control');
  await click('confirm-go');
  assert.deepEqual(sent('begin')[1], {action:'begin', draft_id:'draft-1', execute:true,
    preview_id:'begin-token', workspace_clear:true, take_control:true});
});
