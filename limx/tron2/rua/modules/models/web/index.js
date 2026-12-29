import {capabilities, catalogReader, renderCapabilities} from './catalog.js'
import {modelEditor} from './editor.js'

const paths = {
  down:'m6 9 6 6 6-6',
  plus:'M12 5v14M5 12h14', x:'m6 6 12 12M6 18 18 6',
  refresh:'M20 11a8 8 0 1 0-2.3 6.7M20 4v7h-7',
  edit:'m15 5 4 4M4 20l5-1L21 7a2 2 0 0 0 0-3l-1-1a2 2 0 0 0-3 0L5 15Z',
  trash:'M4 6h16M9 6V3h6v3M6 6l1 15h10l1-15m-6 4v7m4-7v7',
  pulse:'M2 12h5l3-8 4 16 3-8h5',
  image:'M5 3h14q2 0 2 2v14q0 2-2 2H5q-2 0-2-2V5q0-2 2-2ZM3 18l6-6 5 5 3-3 4 4M15 8a1.5 1.5 0 1 0 3 0 1.5 1.5 0 1 0-3 0',
  send:'M21 3 3 10l8 3 3 8ZM11 13 21 3',
}
const protocols = {
  responses:['OpenAI Responses','/v1/responses'],
  messages:['Anthropic Messages','/v1/messages']
}
const icon = name => '<svg width="18" height="18" viewBox="0 0 24 24" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round"><path d="'+paths[name]+'"/></svg>'
const asset = path => new URL(path, import.meta.url)

export async function mount(root, signal) {
  const html = await fetch(asset('tab.html'), {signal})
  if(!html.ok) throw Error()
  const css = document.createElement('link')
  css.rel = 'stylesheet'
  css.href = asset('style.css')
  const styled = new Promise((resolve, reject) => {
    css.onload = resolve
    css.onerror = reject
  })
  root.append(css)
  const [markup] = await Promise.all([html.text(), styled])
  if (signal.aborted) return
  const template = document.createElement('template')
  template.innerHTML = markup
  root.append(template.content)
  const $ = selector => root.querySelector(selector)
  const text = (id, value) => $(id).textContent = value
  for (const i of root.querySelectorAll('[data-icon]')) i.innerHTML = icon(i.dataset.icon)
  const editor = $('#editor'), confirm = $('#confirm')
  let catalog, active, busy = false, toastTimer, imageUrl
  const results = new Map()
  function toast(message) {
    text('#toast', message)
    $('#toast').hidden = false
    clearTimeout(toastTimer)
    toastTimer = setTimeout(() => $('#toast').hidden = true, 3800)
  }

  async function api(path='', method='GET', body) {
    const res = await fetch('/api/models'+path, {
      method, signal,
      headers: body !== undefined ? {'Content-Type':'application/json'} : {},
      body: body !== undefined ? JSON.stringify(body) : undefined,
    })
    const result = await res.json().catch(()=>({detail:'服务响应异常'}))
    if (!res.ok) throw Error(result.detail || '请求失败')
    return result
  }

  function symbol(node, protocol) {
    const img = document.createElement('img')
    img.src = asset(protocol === 'messages' ? 'anthropic.svg' : 'openai.svg')
    img.alt = protocols[protocol][0]
    node.replaceChildren(img)
  }

  const options = await api('/options')
  const reader = catalogReader(api)
  let viewId = 0
  async function showCapabilities(p, refresh=false) {
    const seq = ++viewId
    renderCapabilities($('#capSummary'), capabilities(options, p.model))
    $('#fetchCaps').hidden = !p.configured
    text('#capStatus', p.configured ? '正在查询网关…' : '尚未填写密钥')
    if (!p.configured) return
    try {
      const data = await reader.read(p, refresh)
      if (seq !== viewId || active !== p || signal.aborted) return
      const caps = capabilities(options, p.model, data)
      renderCapabilities($('#capSummary'), caps)
      text('#capStatus', !caps.gateway.id ? '目录未收录此 ID' : data.partial ? '已读取部分目录' : '已读取网关目录')
    } catch (e) {
      if (seq === viewId && active === p && !signal.aborted) text('#capStatus', e.message)
    }
  }
  $('#fetchCaps').onclick = () => showCapabilities(active, true)

  function controls() {
    for (const b of root.querySelectorAll('button')) b.disabled = busy
    if (!active) return
    $('#delete').disabled = busy || (active.id === catalog.default_id && catalog.profiles.length > 1)
    $('#delete').title = $('#delete').disabled ? '先指定其他默认模型' : '删除模型'
    $('#test').disabled = busy || !active.configured
    $('#send').disabled = busy || !active.configured || !$('#prompt').value.trim()
  }

  function displayResult() {
    const r = results.get(active.id)
    $('#answer').className = !r ? 'muted' : r.error ? 'error' : ''
    text('#answer', r?.text || (active.configured ? '等待请求' : '请编辑模型并填写 API Key。'))
    text('#metrics', r?.metrics || '')
  }

  function select(p) {
    active = p
    $('#empty').hidden = !!p
    $('.panel').hidden = !p
    for (const b of root.querySelectorAll('#list [data-id]')) {
      b.setAttribute('aria-pressed', String(p?.id === b.dataset.id))
    }
    controls()
    if (!p) return
    symbol($('#mark'), p.protocol)
    text('#title', p.name)
    text('#model', p.model)
    $('#model').hidden = p.name === p.model
    $('#current').hidden = p.id !== catalog.default_id
    $('#default').hidden = p.id === catalog.default_id
    text('#effort', p.effort || (p.thinking === 'enabled' ? '手动预算' : '跟随模型'))
    const extra = [
      p.verbosity && '回答详略 ' + p.verbosity,
      p.image_detail && '图像细节 ' + p.image_detail,
      p.thinking && '思考模式 ' + p.thinking,
      p.budget_tokens && '思考预算 ' + p.budget_tokens,
      p.service_tier && '服务等级 ' + p.service_tier,
      p.temperature != null && 'Temperature ' + p.temperature,
      p.top_p && 'Top P ' + p.top_p,
      p.top_k && 'Top K ' + p.top_k,
      p.system_prompt && '已设置系统提示词',
    ].filter(Boolean)
    text('#extraSettings', extra.join('  ·  '))
    $('#extraSettings').hidden = !extra.length
    showCapabilities(p)
    text('#protocol', protocols[p.protocol][0])
    text('#tokens', p.max_tokens.toLocaleString() + ' Token')
    text('#timeout', p.timeout_s + ' s')
    displayResult()
  }

  async function load(id) {
    catalog = await api()
    text('#count', catalog.profiles.length)
    const list = $('#list')
    list.replaceChildren()
    for (const p of catalog.profiles) {
      const b = document.createElement('button')
      b.dataset.id = p.id
      b.innerHTML = '<span class="symbol"></span><span class="label"><strong></strong><small></small></span><span class="tag">默认</span>'
      symbol(b.firstChild, p.protocol)
      b.querySelector('strong').textContent = p.name
      b.querySelector('small').textContent = p.configured ? p.base_url.replace(/^https?:\/\//i, '') : '未配置密钥'
      b.title = p.model + ' · ' + p.base_url
      b.lastChild.hidden = p.id !== catalog.default_id
      b.onclick = () => select(p)
      list.append(b)
    }
    select(
      catalog.profiles.find(p => p.id === id)
      || catalog.profiles.find(p => p.id === catalog.default_id)
      || catalog.profiles[0]
      || null
    )
  }

  const openEditor = modelEditor({
    $, text, api, options, reader, symbol, signal,
    save: (uid, data) => action(async () => {
      const {id} = await api(uid ? '/' + uid : '', uid ? 'PUT' : 'POST', data)
      results.delete(id)
      reader.clear()
      editor.close()
      await load(id)
      toast('模型配置已保存')
    }),
  })
  $('#add').onclick = () => openEditor(null)
  $('#edit').onclick = () => openEditor(active)
  $('#delete').onclick = () => {
    text('#confirmTitle', '删除模型配置？')
    text('#description', '将删除「' + active.name + '」在 ' + active.base_url + ' 的配置。此操作无法撤销。')
    confirm.showModal()
  }
  for (const b of root.querySelectorAll('.cancel')) b.onclick = () => b.closest('dialog').close()

  async function action(fn) {
    if (busy) return
    busy = true
    controls()
    try { await fn() }
    catch (e) {
      confirm.close()
      if (editor.open) text('#formError', e.message)
      else toast(e.message)
    } finally {
      busy = false
      controls()
    }
  }

  $('#default').onclick = () => action(async () => {
    await api('/' + active.id + '/default', 'POST')
    await load()
    toast('已设为默认模型')
  })
  $('#destroy').onclick = () => action(async () => {
    await api('/' + active.id, 'DELETE')
    results.delete(active.id)
    reader.clear()
    confirm.close()
    await load()
    toast('已删除模型配置')
  })
  $('#refresh').onclick = () => action(async () => {
    results.clear()
    reader.clear()
    await load(active?.id)
    toast('列表已刷新')
  })

  function removeImage() {
    if (imageUrl) URL.revokeObjectURL(imageUrl)
    imageUrl = null
    $('#file').value = ''
    $('#attachment').hidden = true
    $('#attachment img').removeAttribute('src')
  }
  signal.addEventListener('abort', () => { clearTimeout(toastTimer); removeImage() }, {once: true})
  $('#remove').onclick = removeImage
  $('#attach').onclick = () => $('#file').click()
  $('#file').onchange = () => {
    const file = $('#file').files[0]
    if (!file) return removeImage()
    if (file.size > 4194304 || !['image/png', 'image/jpeg', 'image/webp'].includes(file.type)) {
      removeImage()
      return toast('请选择 4 MiB 以内的 JPG、PNG 或 WebP 图片')
    }
    if (imageUrl) URL.revokeObjectURL(imageUrl)
    imageUrl = URL.createObjectURL(file)
    $('#attachment img').src = imageUrl
    text('#attachment span', file.name)
    $('#attachment').hidden = false
  }
  function readFile(file) {
    return new Promise((resolve, reject) => {
      const fr = new FileReader()
      fr.onload = () => resolve(fr.result)
      fr.onerror = () => reject(Error('无法读取图片'))
      fr.readAsDataURL(file)
    })
  }
  function request(probe) {
    action(async () => {
      const label = probe ? '#test span' : '#send span'
      const prompt = $('#prompt').value.trim()
      const file = $('#file').files[0]
      text(label, '请求中…')
      text('#metrics', '')
      $('#answer').className = 'muted'
      text('#answer', probe ? '正在测试连接…' : '等待模型响应…')
      try {
        const body = probe ? undefined : {prompt, image: file ? await readFile(file) : null}
        const r = await api('/' + active.id + (probe ? '/test' : '/generate'), 'POST', body)
        const metrics = [
          r.elapsed_ms.toLocaleString() + ' ms',
          '输入 ' + (r.usage.input_tokens ?? '—') + ' / 输出 ' + (r.usage.output_tokens ?? '—') + ' Token',
          r.reported_effort && '推理回报 ' + r.reported_effort,
          r.usage.reasoning_tokens != null && '推理 ' + r.usage.reasoning_tokens,
          r.usage.cached_tokens != null && '缓存命中 ' + r.usage.cached_tokens,
        ].filter(Boolean).join('  ·  ')
        results.set(active.id, {text: probe ? '连接成功 · ' + r.text : r.text, metrics})
      } catch (e) {
        results.set(active.id, {text: e.message, error: true})
      } finally {
        text(label, probe ? '测试连接' : '发送')
        displayResult()
      }
    })
  }
  $('#test').onclick = () => request(true)
  $('#send').onclick = () => request(false)
  $('#prompt').oninput = controls
  $('#prompt').onkeydown = e => {
    if (e.key === 'Enter' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); $('#send').click() }
  }
  await load()
}
