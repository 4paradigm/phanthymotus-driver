// Keep gateway facts, reference specs and request settings distinct.
export const number = n => n.toLocaleString('en-US')
const source = (caps, key) => key === 'reference_effort' ? '协议参考' :
  caps.gateway[key] != null ? '网关' : '官方参考'

export function capabilities(options, model, data) {
  const gateway = data?.models.find(x => x.id === model) || {}
  const id = model.split('/').pop().toLowerCase()
  const reference = Object.hasOwn(options.references, id) ? options.references[id] : {}
  const caps = {...reference, ...gateway, gateway, reference}
  if (caps.efforts) {
    for (const key of ['default_effort', 'reference_effort']) {
      if (!caps.efforts.includes(caps[key])) delete caps[key]
    }
  }
  return caps
}

export function suggestProtocol(url, model, caps) {
  const path = url.match(/\/v1\/(responses|messages)\/*$/)
  if (path) return [path[1], '根据接口路径选择']
  if (caps.gateway.protocols?.length === 1) return [caps.protocols[0], '网关声明支持']
  if (caps.reference.protocols) return [caps.reference.protocols[0], '按官方型号建议，可修改']
  let host
  try { host = new URL(url).hostname } catch {}
  if (host === 'api.openai.com') return ['responses', '按官方域名建议']
  if (host === 'api.anthropic.com') return ['messages', '按官方域名建议']
  const id = model.split('/').pop()
  if (/^claude-/i.test(id)) return ['messages', '按模型名建议，需验证']
  if (/^(gpt-|o[134](-|$))/i.test(id)) return ['responses', '按模型名建议，需验证']
  return ['', caps.protocols?.length > 1 ? '网关声明支持两种协议，请选择' : '无法确定，请手动选择']
}

export function renderCapabilities(node, caps) {
  node.replaceChildren()
  function item(title, key, format, wide = false) {
    const block = document.createElement('div')
    if (wide) block.className = 'wide'
    const titleNode = document.createElement('span')
    titleNode.textContent = title
    const val = document.createElement('b')
    val.textContent = caps[key] == null ? '未提供' : format(caps[key])
    block.append(titleNode, val)
    if (caps[key] != null) {
      const label = document.createElement('small')
      label.textContent = source(caps, key)
      block.append(label)
    }
    node.append(block)
  }
  item('输出上限', 'output_limit', number)
  if (caps.input_limit) item('输入上限', 'input_limit', number)
  else item('上下文窗口', 'context_window', number)
  item('默认推理', !caps.default_effort && caps.reference_effort ? 'reference_effort' : 'default_effort', String)
  item('图像输入', 'vision', v => v ? '支持' : '不支持')
  if (caps.default_output) item('默认输出上限', 'default_output', number)
  if (caps.input_limit && caps.gateway.context_window) item('上下文窗口', 'context_window', number)
  item('推理等级', 'efforts', items => items.length ? items.join(' / ') : '不支持', true)
  if (caps.thinking_modes?.length === 1 && caps.thinking_modes[0] === 'adaptive') {
    const note = document.createElement('span')
    note.textContent = '自适应思考'
    node.lastChild.append(note)
  }
}

// Cache by saved profile, never by gateway URL alone. Unsaved credentials stay in the form.
export function catalogReader(api) {
  const cache = new Map()
  const key = p => JSON.stringify([p.id, p.base_url, p.model])
  function read(p, refresh = false) {
    const id = key(p)
    const cached = cache.get(id)
    if (!refresh && cached && cached.expires > Date.now()) return cached.promise
    const promise = api('/discover', 'POST', {profile_id: p.id, base_url: p.base_url, model: p.model})
    cache.set(id, {promise, expires: Date.now() + 300000})
    promise.catch(() => { if (cache.get(id)?.promise === promise) cache.delete(id) })
    return promise
  }
  return {read, clear: () => cache.clear()}
}

// Editable combobox. A saved alias may be usable even if a gateway omits it from the list.
export function modelPicker($, pick) {
  const input = $('#modelInput'), menu = $('#choices'), toggle = $('#showModels')
  let models = [], current = -1, shown = []
  function close() {
    menu.hidden = true
    input.setAttribute('aria-expanded', 'false')
    input.removeAttribute('aria-activedescendant')
    current = -1
  }
  function choose(i) {
    const item = shown[i]
    if (!item) return
    close()
    input.value = item.id
    input.focus()
    pick(item)
  }
  function focus(i) {
    if (current >= 0) menu.children[current]?.setAttribute('aria-selected', 'false')
    current = i
    const row = menu.children[i]
    row.setAttribute('aria-selected', 'true')
    input.setAttribute('aria-activedescendant', row.id)
    row.scrollIntoView({block: 'nearest'})
  }
  function show(all = false) {
    close()
    const q = input.value.trim().toLowerCase()
    shown = models.filter(x => all || !q || [x.id, x.display_name].some(s => s?.toLowerCase().includes(q)))
    if (!shown.length) return
    menu.replaceChildren()
    shown.forEach((item, i) => {
      const row = document.createElement('div')
      row.setAttribute('role', 'option')
      row.setAttribute('aria-selected', 'false')
      row.id = 'model-choice-' + i
      const label = document.createElement('span')
      label.textContent = item.id
      row.append(label)
      if (item.output_limit) {
        const note = document.createElement('small')
        note.textContent = '输出上限 ' + number(item.output_limit)
        row.append(note)
      }
      row.onmousedown = e => e.preventDefault()
      row.onclick = () => choose(i)
      menu.append(row)
    })
    menu.hidden = false
    input.setAttribute('aria-expanded', 'true')
    if (all) {
      const selected = shown.findIndex(x => x.id === input.value)
      if (selected >= 0) focus(selected)
    }
  }
  input.addEventListener('input', () => show())
  input.onclick = () => show(true)
  toggle.onmousedown = e => e.preventDefault()
  toggle.onclick = () => {
    if (!menu.hidden) return close()
    input.focus()
    show(true)
  }
  input.onkeydown = e => {
    if (['ArrowDown', 'ArrowUp'].includes(e.key) && models.length) {
      e.preventDefault()
      if (menu.hidden) show(true)
      focus(current < 0 ? (e.key === 'ArrowDown' ? 0 : shown.length - 1) :
        (current + (e.key === 'ArrowDown' ? 1 : -1) + shown.length) % shown.length)
    } else if (!menu.hidden && e.key === 'Enter' && current >= 0) {
      e.preventDefault()
      choose(current)
    } else if (e.key === 'Escape' && !menu.hidden) {
      e.preventDefault()
      e.stopPropagation()
      close()
    }
  }
  input.onblur = close
  return {set(items) { models = items; close(); menu.replaceChildren() }, show, close}
}
