export async function mount(root, signal) {
  const response = await fetch('/api/harness', {signal})
  if (!response.ok) throw new Error('HTTP ' + response.status)
  const data = await response.json()

  root.innerHTML = `<link rel="stylesheet" href="/tabs/harness/style.css">
  <form>
    <header>
      <div>
        <h2>Harness 配置</h2>
        <small>保存后从下一条指令生效 · 模型参数与密钥在「模型接入」管理</small>
      </div>
      <div>
        <span role="status"></span>
        <button type="button" id="reset">恢复默认</button>
        <button class="primary">保存配置</button>
      </div>
    </header>
    <fieldset>
      <section><h3>执行策略</h3><div id="run"></div></section>
      <section><h3>观测注入</h3><div id="obs"></div></section>
      <section class="wide">
        <h3>系统提示词 <button type="button" id="prompt">还原提示词</button></h3>
        <small>按顺序拼接模型预设与此处内容。对话内可单独覆盖此处的提示词。</small>
        <textarea name="system_prompt" required maxlength="64000"></textarea>
      </section>
      <section><h3>视觉窗口与历史折叠</h3><div id="history"></div></section>
      <section><h3>自动摘要</h3><div id="compact"></div><small id="threshold"></small></section>
      <section class="wide">
        <h3>允许使用的工具</h3>
        <small>只读模式还会排除物理动作。全局开关与标定由「MCP 工具」管理。</small>
        <div id="tools"></div>
      </section>
    </fieldset>
  </form>`

  const $ = s => root.querySelector(s)
  const form = $('form')
  const fields = form.elements

  function field(group, k, title, values) {
    const label = document.createElement('label')
    const input = document.createElement(values && !Array.isArray(values) ? 'select' : 'input')
    input.name = k
    if (input.tagName === 'SELECT') {
      for (const [v, t] of Object.entries(values)) input.add(new Option(t, v))
    } else if (values) {
      input.type = 'number'
      ;[input.min, input.max, input.step] = [values[0], values[1], values[2] || 1]
      input.required = true
    } else {
      input.type = 'checkbox'
    }
    label.append(title, input)
    $(group).append(label)
    return input
  }

  const defaultProfile = data.profiles.find(p => p.id === data.default_id)
  const profiles = {
    '': defaultProfile ? '跟随默认模型 · ' + (defaultProfile.name || defaultProfile.model) : '跟随默认模型',
  }
  for (const p of data.profiles) {
    profiles[p.id] = (p.name || p.model) + (p.configured ? '' : ' · 未配置密钥')
  }
  if (!(data.settings.profile_id in profiles)) {
    profiles[data.settings.profile_id] = '已删除，请重新选择'
  }

  field('#run', 'profile_id', '模型', profiles)
  field('#run', 'execution_mode', '默认模式', {confirm: '单步确认', auto: '自动执行'})
  field('#run', 'max_rounds_per_turn', '最大循环轮数', [1, 999])
  field('#run', 'stream', '流式输出')
  field('#run', 'prompt_caching', '提示词缓存标记 · Messages')

  field('#obs', 'camera_scale', '图像尺寸', {full: '原始分辨率', half: '半分辨率'})
  const camInputs = []
  for (const [k, v] of Object.entries({left_wrist: '左腕', head: '头部', right_wrist: '右腕'})) {
    const el = field('#obs', 'cams', v + '相机')
    el.value = k
    camInputs.push(el)
  }
  for (const [k, v] of Object.entries({tcp: '末端位姿', gripper: '夹爪状态', head: '云台角度'})) {
    field('#obs', 'inject_' + k + '_state', v)
  }

  field('#history', 'keep_recent_image_rounds', '保留最近图片轮数', [0, 30])
  field('#history', 'image_evict_batch_rounds', '图片批量淘汰轮数', [1, 20])
  field('#history', 'pin_initial_images', '保留初始场景')
  field('#history', 'pin_gripper_keyframes', '保留闭爪关键帧')
  field('#history', 'enable_observation_masking', '折叠旧观测')
  field('#history', 'observation_mask_keep_rounds', '完整观测轮数', [1, 40])

  field('#compact', 'auto_compact', '启用自动压缩')
  field('#compact', 'model_context_window', '上下文预算 · Token', [16000, 2000000])
  field('#compact', 'auto_compact_ratio', '触发比例', [0.2, 0.9, 0.01])
  field('#compact', 'auto_compact_cap_tokens', '触发上限 · 0 不限', [0, 2000000])
  field('#compact', 'keep_recent_messages_on_compact', '保留最近消息条数', [2, 40])

  const toolInputs = []
  for (const t of data.tools) {
    const el = field('#tools', 'tool', t.title + (t.enabled ? (t.write ? '' : ' · 只读') : ' · 全局不可用'))
    el.value = t.name
    el.disabled = !t.enabled
    el.parentNode.title = t.name + ' · ' + t.description
    toolInputs.push(el)
  }

  function threshold() {
    const n = Math.min(
      fields.model_context_window.value * fields.auto_compact_ratio.value,
      +fields.auto_compact_cap_tokens.value || Infinity,
    )
    $('#threshold').textContent = fields.auto_compact.checked
      ? '约 ' + Math.floor(n).toLocaleString() + ' Token 时触发'
      : '仅手动压缩'
  }

  const note = t => ($('[role=status]').textContent = t)

  function fill(cfg) {
    for (const [k, v] of Object.entries(cfg)) {
      if (!fields[k]) continue
      if (typeof v === 'boolean') fields[k].checked = v
      else fields[k].value = v
    }
    for (const e of camInputs) e.checked = cfg.inject_cameras.includes(e.value)
    for (const e of toolInputs) e.checked = !e.disabled && !cfg.disabled_tools.includes(e.value)
    threshold()
  }

  fill(data.settings)
  form.oninput = () => {
    threshold()
    note('尚未保存')
  }
  $('#reset').onclick = () => {
    fill(data.defaults)
    note('尚未保存')
  }
  $('#prompt').onclick = () => {
    fields.system_prompt.value = data.defaults.system_prompt
    note('尚未保存')
  }

  form.onsubmit = async e => {
    e.preventDefault()
    const payload = {}
    for (const [k, v] of Object.entries(data.defaults)) {
      if (fields[k]) {
        payload[k] = typeof v === 'boolean'
          ? fields[k].checked
          : typeof v === 'number'
            ? fields[k].valueAsNumber
            : fields[k].value
      }
    }
    payload.inject_cameras = camInputs.filter(x => x.checked).map(x => x.value)
    payload.disabled_tools = toolInputs
      .filter(x => (x.disabled ? data.settings.disabled_tools.includes(x.value) : !x.checked))
      .map(x => x.value)
    try {
      const r = await fetch('/api/harness', {
        method: 'PUT',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(payload),
        signal,
      })
      if (r.ok) {
        data.settings = await r.json()
        fill(data.settings)
        note('已保存')
      } else {
        const err = await r.json().catch(() => ({}))
        note(err.detail || '保存失败')
      }
    } catch (err) {
      if (err?.name !== 'AbortError') note('保存失败，请检查连接')
    }
  }
}
