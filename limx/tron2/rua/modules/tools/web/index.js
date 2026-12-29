export async function mount(root, signal) {
  root.innerHTML = `<link rel="stylesheet" href="/tabs/tools/style.css">
  <header><div class="grow"><h2>MCP 工具</h2><span id="summary"></span></div>
  <button id="all">全部启用</button><button id="none">全部停用</button>
  <button id="cancel" hidden>取消工具动作</button><button id="refresh">刷新</button></header>
  <nav><button id="catalog">工具目录</button><button id="history">调用记录</button>
  <button id="cal">头部标定</button><button id="connect">MCP 接入</button></nav>
  <p role="alert"></p><main></main>`

  const $ = s => root.querySelector(s)
  const main = $('main')
  const alert = $('[role=alert]')
  let data, selected = 'annotate_image_grid', panel = 'catalog', query = '', category = '', running = false
  const drafts = new Map(), outputs = new Map(), urls = []
  const pretty = value => JSON.stringify(value, null, 2)

  function add(parent, tag, text, cls) {
    const el = document.createElement(tag)
    if (text != null) el.textContent = text
    if (cls) el.className = cls
    parent.append(el)
    return el
  }

  function button(parent, text, fn, cls) {
    const b = add(parent, 'button', text, cls)
    b.onclick = guard(fn)
    return b
  }

  function guard(fn) {
    return async (...args) => {
      alert.textContent = ''
      try {
        await fn(...args)
      } catch (e) {
        if (!signal.aborted) alert.textContent = e.message
      }
    }
  }

  function select(parent, values, initial) {
    const el = add(parent, 'select')
    for (const [k, v] of Object.entries(values)) el.add(new Option(v, k))
    el.value = initial
    return el
  }

  async function api(path = '', method = 'GET', body) {
    const opts = {method, signal}
    if (body !== undefined) {
      opts.headers = {'Content-Type': 'application/json'}
      opts.body = JSON.stringify(body)
    }
    const r = await fetch('/api/tools' + path, opts)
    let result = {}
    try {
      result = await r.json()
    } catch {
      result = {}
    }
    if (!r.ok) throw Error(result.detail || '请求失败')
    return result
  }

  function photo(parent, encoded) {
    const bytes = Uint8Array.from(atob(encoded), c => c.charCodeAt(0))
    const url = URL.createObjectURL(new Blob([bytes], {type: 'image/jpeg'}))
    urls.push(url)
    const img = add(parent, 'img')
    img.src = url
    return img
  }

  function clearPhotos() {
    for (const url of urls.splice(0)) URL.revokeObjectURL(url)
  }
  signal.addEventListener('abort', clearPhotos, {once: true})

  function definitions(box, defs) {
    const format = select(box, {mcp: 'MCP', anthropic: 'Anthropic', openai: 'OpenAI'}, 'mcp')
    const pre = add(box, 'pre')
    format.onchange = () => {
      pre.textContent = pretty(defs[format.value])
    }
    format.onchange()
  }

  function catalog() {
    main.innerHTML = `<div class="grid"><aside><input placeholder="搜索工具名、功能" type="search"><div id="kind"></div><div id="list"></div></aside><section id="detail"></section></div>`
    if (!data.tools.some(x => x.name === selected) && data.tools.length) selected = data.tools[0].name
    const search = $('aside input')
    const kind = select($('#kind'), {'': '全部分类', ...data.kinds}, category)
    search.value = query

    const status = t =>
      t.enabled
        ? (t.modifies_robot_state ? '动作' : '只读')
        : (t.requires_calibration && !data.calibration.calibrated ? '需标定' : '已停用')

    function list() {
      const box = $('#list')
      box.replaceChildren()
      for (const t of data.tools) {
        if (category && t.kind !== category || !(t.name + t.title + t.description).toLowerCase().includes(query.toLowerCase())) continue
        const row = button(box, t.title, () => {
          selected = t.name
          list()
          detail()
        }, selected === t.name ? 'selected' : '')
        add(row, 'small', t.name)
        add(row, 'span', status(t), t.enabled ? 'enabled' : '')
      }
      if (!box.children.length) add(box, 'p', '没有匹配的工具')
    }

    search.oninput = () => {
      query = search.value
      list()
    }
    kind.onchange = () => {
      category = kind.value
      list()
    }

    function detail() {
      clearPhotos()
      const box = $('#detail')
      const t = data.tools.find(x => x.name === selected) || data.tools[0]
      box.replaceChildren()
      if (!t) {
        add(box, 'p', '暂无可用工具')
        return
      }
      selected = t.name
      const header = add(box, 'header')
      add(header, 'h3', t.title, 'grow')
      add(header, 'span', t.kind_label + ' · ' + status(t))
      button(header, t.enabled ? '全局停用' : '全局启用', async () => {
        await api('/' + t.name, 'PATCH', {enabled: !t.enabled})
        await render()
      }).disabled = !t.enabled && Boolean(t.requires_calibration && !data.calibration.calibrated)
      add(box, 'code', t.name)
      add(box, 'p', t.description)
      if (t.unit_notes) add(box, 'small', t.unit_notes)
      const more = add(box, 'details')
      add(more, 'summary', '调用链与 Schema')
      if (t.pipeline) add(more, 'p', t.pipeline)
      add(more, 'small', [t.source_module, ...(t.dependencies || [])].filter(Boolean).join(' · '))
      definitions(more, t.definitions)

      const form = add(box, 'form')
      add(form, 'h4', '在线调试')
      const schema = t.input_schema || {properties: {}}
      const props = schema.properties || {}
      const args = drafts.get(t.name) || {}
      const inputs = {}
      drafts.set(t.name, args)

      for (const [k, s] of Object.entries(props)) {
        const label = add(form, 'label')
        add(label, 'b', k + (schema.required?.includes(k) ? ' *' : ''))
        const choices = s.enum || (s.type === 'boolean' ? ['true', 'false'] : null)
        const value = args[k] ?? s.default ?? ''
        const e = inputs[k] = choices
          ? select(label, {'': '未指定', ...Object.fromEntries(choices.map(x => [x, x]))}, String(value))
          : add(label, 'input')
        if (!choices) {
          e.type = s.type === 'string' ? 'text' : 'number'
          e.step = s.type === 'integer' ? '1' : 'any'
          if (s.minimum != null) e.min = s.minimum
          if (s.maximum != null) e.max = s.maximum
          e.value = value
        }
        e.required = Boolean(schema.required?.includes(k))
        e.oninput = () => {
          args[k] = e.value
        }
        add(label, 'small', s.description)
      }

      const invoke = add(form, 'button', t.modifies_robot_state ? '确认并执行真实动作' : '运行只读工具', 'primary')
      invoke.disabled = running || !t.enabled
      const output = add(box, 'div')

      function show() {
        const result = outputs.get(t.name)
        output.replaceChildren()
        if (!result) return
        const {images_preview, ...receipt} = result
        add(output, 'h4', '最近调试结果 · ' + result.status)
        for (const im of images_preview || []) {
          add(output, 'small', im.label)
          photo(output, im.data_b64)
        }
        add(output, 'pre', pretty(receipt))
      }
      show()

      form.onsubmit = guard(async e => {
        e.preventDefault()
        if (running || invoke.disabled) return
        const values = {}
        for (const [k, el] of Object.entries(inputs)) {
          if (el.value === '') continue
          const type = props[k].type
          values[k] = type === 'boolean' ? el.value === 'true' : type === 'string' ? el.value : Number(el.value)
        }
        if (t.modifies_robot_state && !confirm('这将驱动真实机器人，且不经过 RUA 单步确认。确认执行 ' + t.title + '？\n' + pretty(values))) return
        $('#cancel').hidden = !t.modifies_robot_state
        running = true
        invoke.disabled = true
        invoke.textContent = '正在调用…'
        try {
          outputs.set(t.name, await api('/' + t.name + '/call', 'POST', {arguments: values}))
        } finally {
          $('#cancel').hidden = true
          running = false
          if (!signal.aborted) await render()
        }
      })
    }

    list()
    detail()
  }

  async function history() {
    const box = add(main, 'section')
    const rows = (await api('/history?limit=100')).items
    add(box, 'h3', '最近调用 · ' + rows.length)
    if (!rows.length) add(box, 'p', '暂无记录。这里汇总 RUA、Web 调试和 MCP 调用。')
    for (const r of rows) {
      const d = add(box, 'details')
      add(d, 'summary', [new Date(r.timestamp).toLocaleString(), r.title, r.caller, r.status, r.elapsed_s + ' s'].join('　'))
      add(d, 'pre', pretty(r))
    }
  }

  function connect() {
    const box = add(main, 'section')
    add(box, 'h3', 'MCP · HTTP POST')
    add(box, 'pre', location.origin + (data.mcp_endpoint || '/mcp'))
    add(box, 'p', '支持 initialize、ping、resources/list、tools/list、tools/call。外部调用直接执行，不经过 RUA 人工确认，请仅向可信客户端开放。')
    add(box, 'pre', pretty({
      jsonrpc: '2.0',
      id: 1,
      method: 'tools/call',
      params: {name: 'annotate_image_grid', arguments: {camera: 'head'}},
    }))
    add(box, 'h4', '已启用工具定义')
    const defs = {}
    for (const k of ['mcp', 'anthropic', 'openai']) {
      defs[k] = data.tools.filter(t => t.enabled).map(t => t.definitions[k])
    }
    definitions(box, defs)
  }

  function calibration() {
    const saved = data.calibration
    const key = 'rua.tools.calibration'
    const draft = JSON.parse(sessionStorage.getItem(key) || 'null') || {
      points: [],
      default_table_z_mm: saved.default_table_z_mm ?? -393,
    }
    const persist = () => sessionStorage.setItem(key, JSON.stringify(draft))
    const box = add(main, 'section')
    add(box, 'h3', '固定头部视角标定')
    add(
      box,
      'p',
      saved.calibrated
        ? saved.model_type + ' · ' + saved.point_count + ' 点 · 重投影 RMSE ' + saved.rmse_px + ' px · 最大误差 ' + saved.max_error_px + ' px'
        : '未标定 · 3 个空间工具不可用',
    )
    add(box, 'p', '在机器人操控页调整手臂，保持云台固定。停稳后采集，点击头图中对应的 TCP 中心，每次采集记录一点。平面标定需至少 4 个同高点，完整投影需至少 6 个非共面点，高度跨度 ≥ 25 mm。草稿保留在当前浏览器标签页。')
    const row = add(box, 'header')
    const arm = select(row, {left: '左臂', right: '右臂'}, 'left')
    const view = add(box, 'div')
    const points = add(box, 'div')

    function redraw() {
      points.replaceChildren()
      add(points, 'h4', '采样草稿 · ' + draft.points.length + ' 点')
      draft.points.forEach((p, i) => {
        const r = add(points, 'header')
        add(r, 'code', (i + 1) + ' · ' + p.arm + ' · 像素 ' + [p.px, p.py].join(', ') + ' · TCP (mm) ' + p.base_xyz_mm.join(', '), 'grow')
        button(r, '移除', () => {
          draft.points.splice(i, 1)
          persist()
          redraw()
        })
      })
    }

    button(row, '采集头图与 TCP', async () => {
      const {pose, tcp, image} = await api('/calibration/head/sample')
      const side = arm.value
      if (!tcp[side]) throw Error('没有该臂的 TCP')
      if (
        draft.points.length && (
          pose.serial !== draft.pose.serial
          || ['pitch_deg', 'yaw_deg'].some(k => Math.abs(pose[k] - draft.pose[k]) > 0.5)
          || image.width !== draft.image_width
          || image.height !== draft.image_height
        )
      ) {
        throw Error('设备、云台姿态或图像尺寸已变化，请重新采样')
      }
      view.replaceChildren()
      clearPhotos()
      add(view, 'p', side + ' · TCP (mm) ' + tcp[side].join(', '))
      const im = photo(view, image.data_base64)
      im.className = 'target'
      im.onclick = e => {
        if (!draft.points.length) {
          Object.assign(draft, {pose, image_width: image.width, image_height: image.height})
        }
        const r = im.getBoundingClientRect()
        draft.points.push({
          arm: side,
          base_xyz_mm: tcp[side],
          px: Math.round((e.clientX - r.left) * image.width / r.width),
          py: Math.round((e.clientY - r.top) * image.height / r.height),
        })
        view.replaceChildren()
        persist()
        redraw()
      }
    })
    button(row, '清空草稿', () => {
      draft.points = []
      persist()
      redraw()
    })
    redraw()

    const bar = add(box, 'header')
    const z = add(add(bar, 'label', '桌面 Z (mm) '), 'input')
    z.type = 'number'
    z.value = draft.default_table_z_mm
    z.onchange = () => {
      draft.default_table_z_mm = z.valueAsNumber
      persist()
    }
    button(bar, '求解并保存', async () => {
      if (draft.points.length < 4) throw Error('至少采集 4 个点')
      if (!confirm('保存将替换已有标定并允许使用相关空间工具，确认继续？')) return
      await api('/calibration/head/solve', 'POST', draft)
      sessionStorage.removeItem(key)
      await render()
    }, 'primary')
    if (saved.calibrated) {
      button(bar, '删除标定', async () => {
        if (confirm('删除标定并停用空间工具？')) {
          await api('/calibration/head', 'DELETE')
          await render()
        }
      })
      const d = add(box, 'details')
      add(d, 'summary', '查看已保存的点和矩阵')
      add(d, 'pre', pretty(saved))
    }
  }

  async function render() {
    data = await api()
    $('#summary').textContent =
      data.summary.enabled_tools + ' / ' + data.summary.total_tools + ' 已启用 · '
      + (data.calibration.calibrated ? '头部已标定' : '头部未标定')
    for (const b of root.querySelectorAll('nav button')) {
      b.className = b.id === panel ? 'selected' : ''
    }
    clearPhotos()
    main.replaceChildren()
    await ({catalog, history, connect, cal: calibration})[panel]()
  }

  for (const b of root.querySelectorAll('nav button')) {
    b.onclick = guard(() => {
      panel = b.id
      return render()
    })
  }
  for (const id of ['all', 'none']) {
    $('#' + id).onclick = guard(async () => {
      if (!confirm('确认' + (id === 'all' ? '启用全部可用工具' : '全局停用所有工具') + '？这会影响 RUA 与 MCP。')) return
      await api('/toggle-all', 'POST', {enabled: id === 'all'})
      await render()
    })
  }
  $('#cancel').onclick = guard(async () => {
    const res = await api('/cancel', 'POST')
    alert.textContent = res.message || '已请求取消'
  })
  $('#refresh').onclick = guard(render)
  await render()
}
