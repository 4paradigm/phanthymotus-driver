import {capabilities, modelPicker, number, suggestProtocol, renderCapabilities} from './catalog.js'

const effortLabels = {none:'关闭', minimal:'最低', low:'低', medium:'中', high:'高', xhigh:'极高', max:'最高'}
const thinkingLabels = {adaptive:'自适应', disabled:'关闭', enabled:'手动预算'}
const tierLabels = {auto:'自动', default:'标准', priority:'优先', ultrafast:'极速', flex:'弹性', standard_only:'仅标准'}
const samplers = {temperature:'Temperature', top_p:'Top P', top_k:'Top K'}
const optionsFor = (names, labels) => names.map(name => [name, labels[name] + ' · ' + name])

function choices(el, items, value = '') {
  el.replaceChildren(...items.map(([id, label]) => new Option(label, id)))
  el.value = items.some(([id]) => id === value) ? value : ''
}

function visible(row, show) {
  row.hidden = !show
  for (const el of row.querySelectorAll('input,select')) el.disabled = !show
}

export function modelEditor({$, text, api, options, reader, symbol, save, signal}) {
  const editor = $('#editor'), form = $('#editor form'), f = form.elements
  const name = f.namedItem('name')
  const picker = modelPicker($, item => selectModel(item.id))
  let editing, data, requestId = 0, pending, fetched, showOnArrival
  let manualProtocol, manualLimit, manualName, protocolChosen, typedFor
  const model = () => f.model.value.trim()
  const url = () => f.base_url.value.trim().replace(/\/+$/, '')
  const base = () => url().replace(/\/v1(?:\/(?:responses|messages))?$/, '')
  const canKeep = () => editing?.configured && base() === editing.base_url
  const credentials = () => url() && f.base_url.validity.typeMismatch === false && (f.api_key.value.trim() || canKeep())
  const meta = () => capabilities(options, model(), data)

  function updateKey() {
    f.api_key.required = !canKeep()
    f.api_key.placeholder = canKeep() ? '••••••••••••' : '输入网关密钥'
  }

  function updateSampler() {
    const mode = f.sampler.value
    visible($('#valueRow'), !!mode)
    f.value.required = !!mode
    f.value.min = mode === 'top_k' ? '1' : mode === 'top_p' ? '0.000001' : '0'
    f.value.max = mode === 'top_k' ? '' : '1'
    f.value.step = mode === 'top_k' ? '1' : 'any'
    f.value.placeholder = mode === 'top_k' ? '正整数' : mode === 'top_p' ? '大于 0，至多 1' : '0 – 1'
  }

  function limits(caps) {
    const max = Number(f.max_tokens.value)
    const supported = caps.output_limit
    $('#useLimit').hidden = !supported || supported > 256000 || supported < 32 || max === supported
    const warning = max > supported
      ? '超出' + (caps.gateway.output_limit ? '网关声明' : '官方参考') + '的 ' + number(supported) + ' Token 上限，可能被拒绝。'
      : ''
    text('#limitHint', warning)
    $('#limitHint').hidden = !warning
    f.budget_tokens.max = String(max - 1)
  }

  function updateParameters(initial) {
    const protocol = f.protocol.value, messages = protocol === 'messages'
    const caps = meta()
    const values = initial || Object.fromEntries(Array.from(form.querySelectorAll('select')).map(el => [el.name, el.value]))
    for (const row of form.querySelectorAll('[data-for]')) visible(row, row.dataset.for === protocol)
    const thinking = messages ? caps.thinking_modes ?? ['adaptive', 'disabled', 'enabled'] : []
    const adaptiveOnly = thinking.length === 1 && thinking[0] === 'adaptive'
    choices(f.thinking, [['', adaptiveOnly ? '自适应 · 始终开启' : '跟随模型'], ...optionsFor(thinking, thinkingLabels)], values.thinking)
    f.thinking.disabled = !messages || !thinking.length || (adaptiveOnly && !values.thinking)
    const manual = f.thinking.value === 'enabled'
    visible($('#budgetRow'), manual)
    const available = (options.efforts[protocol] || []).filter(v => !caps.efforts || caps.efforts.includes(v))
    const knownDefault = caps.default_effort || caps.reference_effort
    const defaultLabel = knownDefault ? '跟随模型 · ' + knownDefault : '跟随模型'
    const inactive = manual ? '使用手动预算' : !protocol ? '请先选择协议' : available.length ? '' : '不支持推理等级'
    choices(f.effort, [['', inactive || defaultLabel], ...optionsFor(available, effortLabels)], manual ? '' : values.effort)
    f.effort.disabled = !!inactive
    text('#effortHint', !protocol ? '' : manual ? '思考预算必须低于输出上限' : knownDefault
      ? (caps.gateway.default_effort ? '网关默认' : caps.default_effort ? '官方参考' : '协议参考') + ' ' + knownDefault
      : !caps.efforts ? '协议候选项，需网关支持' : '网关未声明默认等级')
    const required = Object.entries(options.required_tiers || {}).find(([prefix]) => model().startsWith(prefix))?.[1]
    const tier = f.service_tier
    const selected = tier.dataset.fixed && !initial ? '' : values.service_tier
    tier.dataset.fixed = required || ''
    choices(tier, required ? optionsFor([required], tierLabels) :
      [['', '跟随网关'], ...optionsFor(options.tiers[protocol] || [], tierLabels)], required || selected)
    f.protocol.setCustomValidity(required && protocol !== 'responses' ? '此型号需要 Responses 协议。' : '')
    const allowSampling = caps.sampling !== false && !['adaptive', 'enabled'].includes(f.thinking.value)
    const modes = messages ? ['temperature', 'top_p', 'top_k'] : ['temperature', 'top_p']
    const sampler = initial ? modes.find(k => initial[k] != null) : values.sampler
    const keepLegacy = editing?.model === model() && editing?.[sampler] != null && modes.includes(sampler)
    const enable = allowSampling || keepLegacy
    choices(f.sampler, [['', enable ? '模型默认' : '当前模型使用默认采样'],
      ...(enable ? modes.map(k => [k, samplers[k]]) : [])], sampler)
    f.sampler.disabled = !enable
    if (initial) f.value.value = sampler ? initial[sampler] : ''
    updateSampler()
    limits(caps)
    text('#advancedSummary', messages ? '思考模式、采样与系统提示词' : '回答详略、图像细节与系统提示词')
    $('#editCaps').hidden = !model()
    if (model()) renderCapabilities($('#editCaps'), caps)
  }

  function render(initial) {
    const caps = meta()
    const [suggestion, reason] = suggestProtocol(url(), model(), caps)
    if (!manualProtocol) f.protocol.value = suggestion
    const protocol = f.protocol.value
    const mismatch = /\/v1\/(messages|responses)$/.test(url()) && !url().endsWith('/' + protocol)
    f.base_url.setCustomValidity(mismatch ? '地址末尾的接口与所选协议不一致，请调整协议或填写网关根地址。' : '')
    $('#providerIcon').hidden = !protocol
    if (protocol) symbol($('#providerIcon'), protocol)
    text('#protocolHint', manualProtocol
      ? (suggestion && suggestion !== protocol ? '当前手选 · 建议 ' + (suggestion === 'messages' ? 'Messages' : 'Responses') : editing && protocol === editing.protocol ? '当前配置' : '手动选择')
      : reason)
    $('#autoProtocol').hidden = !manualProtocol || !suggestion
    if (!manualName) name.value = caps.display_name || ''
    if (!manualLimit) {
      const initialLimit = caps.default_output || caps.output_limit || 32000
      f.max_tokens.value = Math.max(32, Math.min(initialLimit, caps.output_limit || 256000, 256000))
    }
    updateParameters(initial)
  }

  function resetCatalog() {
    requestId++
    pending = null
    data = null
    fetched = undefined
    showOnArrival = false
    picker.set([])
    text('#discoverLabel', '获取模型')
    text('#catalogStatus', '')
  }

  async function discover({force = false, show = false} = {}) {
    if (!credentials()) {
      if (force) (url() && !f.base_url.validity.typeMismatch ? f.api_key : f.base_url).reportValidity()
      return
    }
    const id = model()
    if (pending === id) {
      if (show) showOnArrival = true
      return
    }
    if (!force && fetched === id) return
    showOnArrival = show
    const seq = ++requestId
    pending = id
    text('#discoverLabel', '获取中…')
    text('#catalogStatus', '')
    try {
      const body = {base_url: base()}
      if (f.api_key.value.trim()) body.api_key = f.api_key.value.trim()
      else body.profile_id = editing.id
      if (id && !/\s/.test(id)) body.model = id
      const same = body.profile_id && id === editing.model
      const result = await (same ? reader.read(editing, force) : api('/discover', 'POST', body))
      if (seq !== requestId || !editor.open || signal.aborted) return
      fetched = id
      data = result
      const openList = !$('#choices').hidden || (f.model.matches(':focus') && !model())
      picker.set(data.models)
      const count = data.models.length
      if (!count) text('#catalogStatus', '网关返回空目录，可手动输入。')
      else if (data.partial) text('#catalogStatus', '目录不完整，可手动输入。')
      render()
      if (count && (showOnArrival || openList)) {
        f.model.focus()
        picker.show(showOnArrival || !model())
      }
    } catch (error) {
      if (seq !== requestId || signal.aborted) return
      text('#catalogStatus', (data ? '刷新失败，保留上次目录。' : '') + error.message)
    } finally {
      if (seq === requestId) {
        pending = null
        text('#discoverLabel', '获取模型')
      }
    }
  }

  function selectModel(id) {
    if (!protocolChosen && editing?.model !== id) manualProtocol = false
    render()
    if (id && credentials()) discover()
  }

  f.base_url.oninput = () => {
    if (typedFor && typedFor !== base()) {
      f.api_key.value = ''
      typedFor = null
    }
    resetCatalog()
    updateKey()
    if (!protocolChosen && (!editing || base() !== editing.base_url || /\/v1\/(messages|responses)$/.test(url()))) {
      manualProtocol = false
    }
    render()
  }
  f.api_key.oninput = () => { typedFor = base(); resetCatalog(); render() }
  f.api_key.onchange = () => discover()
  f.base_url.onchange = () => { if (credentials()) discover() }
  f.model.onfocus = () => { if (!data && pending === null) discover() }
  f.model.oninput = () => {
    if (!protocolChosen) manualProtocol = false
    render()
  }
  f.model.onchange = () => selectModel(model())
  name.oninput = () => { manualName = true }
  f.protocol.onchange = () => { protocolChosen = manualProtocol = true; render() }
  $('#autoProtocol').onclick = () => { protocolChosen = manualProtocol = false; render() }
  f.max_tokens.oninput = () => { manualLimit = true; limits(meta()) }
  $('#useLimit').onclick = () => {
    f.max_tokens.value = meta().output_limit
    manualLimit = true
    limits(meta())
  }
  f.sampler.onchange = () => { f.value.value = ''; updateSampler() }
  f.thinking.onchange = () => {
    if (['enabled', 'adaptive'].includes(f.thinking.value)) f.sampler.value = ''
    updateParameters()
  }
  $('#discover').onclick = () => discover({force: true, show: true})
  form.addEventListener('invalid', e => {
    if (e.target.closest('details')) $('#advanced').open = true
  }, true)
  form.onsubmit = e => {
    e.preventDefault()
    const payload = Object.fromEntries([...new FormData(form)].filter(([, v]) => v.trim()))
    if (!payload.name || !payload.model) return text('#formError', '请填写配置名称和 Model Name。')
    if (payload.sampler) payload[payload.sampler] = Number(payload.value)
    delete payload.sampler
    delete payload.value
    text('#formError', '')
    save(editing?.id, payload)
  }
  editor.onclose = () => { resetCatalog(); f.api_key.value = ''; editing = null }

  return function open(p) {
    editing = p
    typedFor = null
    form.reset()
    resetCatalog()
    manualName = manualProtocol = manualLimit = !!p
    protocolChosen = false
    text('#formError', '')
    text('#editTitle', p ? '编辑模型' : '添加模型')
    $('#advanced').open = false
    for (const [key, value] of Object.entries(p || {})) {
      const el = f.namedItem(key)
      if (el && value != null) el.value = value
    }
    updateKey()
    f.sampler.disabled = false
    render(p)
    editor.showModal()
    $('.form-content').scrollTop = 0
    if (p?.configured) discover()
  }
}
