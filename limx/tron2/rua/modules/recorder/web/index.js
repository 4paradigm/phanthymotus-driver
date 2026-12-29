const apiRoot = '/api/recorder'
const draftKey = 'rua.recorder.task'
const phases = {moving: '移动中', settling: '等待停稳', idle: '静止'}
const automatic = {armed: '等待递水', recording: '自动录制中', saving: '正在归档', error: '自动录制异常'}
const cameras = {head: '头部', left_wrist: '左腕', right_wrist: '右腕'}
const count = n => Number.isFinite(n) ? n.toLocaleString('zh-CN') : '—'
const seconds = n => Number.isFinite(n) ? n.toFixed(2) + ' s' : '—'
const hz = n => Number.isFinite(n) ? n.toFixed(1) + ' Hz' : '—'
// The ZIP manifest retains the exact nanosecond integers. Display local
// wall times only at millisecond resolution, never send them back for trimming.
const wallTime = ns => new Date(Math.trunc(ns / 1e6)).toLocaleTimeString('zh-CN', {
  hour: '2-digit', minute: '2-digit', second: '2-digit', fractionalSecondDigits: 3, hour12: false,
})
const verdict = ok => ok === true ? '自检通过' : ok === false ? '自检未通过' : '尚未自检'

function add(parent, tag, text, cls) {
  const node = document.createElement(tag)
  if (text != null) node.textContent = text
  if (cls) node.className = cls
  parent.append(node)
  return node
}

function topicTable(parent, topics, live) {
  const table = add(parent, 'table')
  const header = add(add(table, 'thead'), 'tr')
  for (const column of live ? ['采集通道', '频率', '写入', '丢包'] : ['Topic', '频率', '帧数']) add(header, 'th', column)
  const body = add(table, 'tbody')
  for (const t of topics) {
    const row = add(body, 'tr')
    add(row, 'td', t.label || t.topic).title = t.topic
    add(row, 'td', hz(t.hz))
    add(row, 'td', count(live ? t.written : t.frames))
    if (live) add(row, 'td', count(t.dropped), t.dropped ? 'bad' : '')
  }
}

export async function mount(root, signal) {
  root.innerHTML = `<link rel="stylesheet" href="/tabs/recorder/style.css">
  <header><div class="grow"><h2>数据采集</h2><small>VLA · 10 路 · 目标 15 Hz · ROS 2 Bag</small></div>
    <button id="refresh">刷新</button></header>
  <p id="offline" role="alert"></p>
  <div class="grid">
    <section>
      <header><h3 class="grow">录制控制</h3><strong id="state" role="status">读取状态中</strong></header>
      <label for="task">固定任务文本</label>
      <textarea id="task" rows="3" maxlength="1000" placeholder="例如，把低台上的矿泉水瓶直立放到前方高台。" disabled></textarea>
      <div class="actions"><button id="start" class="primary" disabled>开始录制</button>
        <button id="save" disabled>保存并自检</button><button id="discard" class="danger" disabled>丢弃</button></div>
      <small>手动录制会持续到保存或丢弃。切换页面不会停止录制。</small>
      <div class="auto">
        <header><h3 class="grow">递水自动录制</h3><button id="auto" aria-pressed="false" disabled>开启</button></header>
        <small>仅采集低台到高台的直立搬运动作，跳过回程和模型等待。开启此功能不会驱动机械臂。</small>
      </div>
      <p id="fault" role="alert"></p><p id="notice" role="status"></p>
    </section>
    <section>
      <header><h3 class="grow">采集状态</h3><span id="motion"></span></header>
      <div class="stats">
        <div><small>时长</small><b id="duration">—</b></div>
        <div><small>写入</small><b id="written">—</b></div>
        <div><small>丢包</small><b id="dropped">—</b></div>
        <div><small>队列</small><b id="queue">—</b></div>
      </div>
      <small id="bridge"></small><div id="channels"></div>
    </section>
  </div>
  <section id="archives"><header><h3 class="grow">录包归档 <span id="total"></span></h3>
    <code id="path"></code></header>
    <div id="files"></div>
  </section>
  <dialog aria-labelledby="report-title"><header><h3 id="report-title" class="grow">自检报告</h3>
    <button id="close">关闭</button></header><div id="report"></div></dialog>`
  const $ = s => root.querySelector(s)
  const task = $('#task'), automaticButton = $('#auto'), notice = $('#notice')
  let state, busy = false, timer, version = 0, archiveKey, draftLoaded = false

  const say = (message, failed = false) => {
    notice.textContent = message
    notice.className = failed ? 'bad' : ''
  }

  async function request(path, body) {
    const init = {signal}
    if (body !== undefined) {
      init.method = 'POST'
      init.headers = {'Content-Type': 'application/json'}
      init.body = JSON.stringify(body)
    }
    const response = await fetch(apiRoot + path, init)
    const result = await response.json()
    if (!response.ok) throw Error(result.detail?.message || result.detail || '请求失败')
    return result
  }

  function controls() {
    const auto = state?.auto?.enabled === true
    const locked = busy || !state
    const idle = state?.state === 'idle' && !state?.recording && !['saving', 'recording'].includes(state?.auto_state)
    const manual = state?.state === 'recording' && !auto
    task.disabled = locked || auto || !idle
    $('#start').disabled = task.disabled || !task.value.trim()
    $('#save').disabled = $('#discard').disabled = locked || !manual
    automaticButton.disabled = locked || !idle || (!auto && !task.value.trim())
    automaticButton.textContent = auto ? '关闭自动录制' : '开启自动录制'
    automaticButton.setAttribute('aria-pressed', String(auto))
    for (const b of root.querySelectorAll('#files button')) b.disabled = locked || !idle
    $('#refresh').disabled = busy
  }

  function render(s) {
    const rec = s.recording, auto = s.auto, bridge = s.bridge || {}
    if (rec) task.value = rec.task
    else if (auto.enabled) task.value = auto.task
    else if (!draftLoaded) {
      task.value = auto.task || ''
      try { task.value = localStorage.getItem(draftKey) || task.value } catch {}
    }
    draftLoaded = true
    $('#state').textContent = s.state === 'saving' ? '正在归档' : automatic[s.auto_state] || (rec ? '手动录制中' : '空闲')
    $('#state').className = s.auto_state === 'error' ? 'bad' : rec ? 'active' : ''
    $('#motion').textContent = phases[s.motion?.phase] || '—'
    $('#duration').textContent = seconds(rec?.duration_s)
    $('#written').textContent = count(rec?.total_written)
    $('#dropped').textContent = count(rec?.total_dropped)
    $('#dropped').className = rec?.total_dropped ? 'bad' : ''
    $('#queue').textContent = count(rec?.queue_depth)
    $('#bridge').textContent = bridge.connected
      ? ['遥测 ' + hz(bridge.telemetry_hz), ...Object.entries(cameras).map(([key, name]) => {
          const cam = bridge.cameras?.[key]
          return name + ' ' + (cam?.streaming ? hz(cam.hz) : '等待图像')
        })].join(' · ')
      : '相机桥未连接'
    const channels = $('#channels')
    channels.replaceChildren()
    if (rec?.topics?.length) topicTable(channels, rec.topics, true)
    else add(channels, 'small', '开始录制后显示三路 RGB、三路深度、关节和末端的状态与目标。')
    $('#fault').textContent = [s.auto_error, rec?.writer_error, bridge.last_error].filter(Boolean).join(' · ')
  }

  function report(data) {
    const box = $('#report')
    box.replaceChildren()
    add(box, 'strong', verdict(data.passed), data.passed ? '' : 'bad')
    add(box, 'p', data.archive)
    add(box, 'p', data.task)
    add(box, 'small', [seconds(data.duration_s), '写入 ' + count(data.total_written), '丢包 ' + count(data.total_dropped)].join(' · '))
    for (const error of data.errors || []) add(box, 'p', error, 'bad')
    for (const warning of data.warnings || []) add(box, 'p', warning)
    for (const pair of data.sync_pairs || []) {
      const timing = pair.missing ? '缺少配对' : '最大时间差 ' + pair.max_skew_ms + ' ms'
      add(box, 'p', pair.rgb_topic + ' · ' + timing, pair.passed ? '' : 'bad')
    }
    if (data.topics?.length) topicTable(box, data.topics, false)
    $('dialog').showModal()
  }

  function files(data) {
    const list = $('#files')
    list.replaceChildren()
    $('#path').textContent = data.data_dir
    $('#total').textContent = count(data.records.length)
    if (!data.records.length) add(list, 'small', '暂无录制文件。')
    for (const r of data.records) {
      const path = '/records/' + encodeURIComponent(r.filename)
      const row = add(list, 'article')
      const text = add(row, 'div', null, 'grow')
      add(text, 'b', r.task || '未命名')
      add(text, 'small', r.filename)
      if (r.started_at_ns && r.ended_at_ns) {
        const label = r.motion?.direction === 'upper' ? '递水' : '手动'
        add(text, 'small', label + ' · ' + wallTime(r.started_at_ns) + ' – ' + wallTime(r.ended_at_ns))
      }
      add(row, 'span', seconds(r.duration_s))
      add(row, 'span', (r.size_bytes / 1048576).toFixed(1) + ' MiB')
      add(row, 'span', verdict(r.validation_passed), r.validation_passed === false ? 'bad' : '')
      const check = add(row, 'button', '自检')
      check.onclick = () => submit(check, path + '/validate', {}, report)
      const a = add(row, 'a', '下载 ZIP')
      a.href = apiRoot + path
      a.download = r.filename
    }
  }

  async function refresh(force = false) {
    if (busy || signal.aborted) return
    clearTimeout(timer)
    const token = ++version
    try {
      const s = await request('/status?monitor=1')
      if (token !== version || signal.aborted) return
      state = s
      render(s)
      const key = [s.records_count, s.last_saved?.filename].join('/')
      if (force || archiveKey !== key) {
        const data = await request('/records')
        if (token !== version || signal.aborted) return
        files(data)
        archiveKey = key
      }
      $('#offline').textContent = ''
    } catch (e) {
      if (token !== version || signal.aborted) return
      state = null
      $('#state').textContent = '状态未知'
      $('#offline').textContent = '读取失败，稍后重试。' + e.message
    } finally {
      if (token === version && !signal.aborted) {
        controls()
        timer = setTimeout(refresh, state?.recording ? 1000 : 3000)
      }
    }
  }

  async function submit(button, path, body, onDone) {
    if (button.disabled || busy) return
    busy = true
    version++
    clearTimeout(timer)
    controls()
    say(button.textContent + '…')
    try {
      const data = await request(path, body)
      if (signal.aborted) return
      say('')
      onDone(data)
    } catch (e) {
      if (!signal.aborted) say(e.message, true)
    } finally {
      busy = false
      await refresh(true)
    }
  }

  task.oninput = () => {
    try { localStorage.setItem(draftKey, task.value) } catch {}
    controls()
  }
  $('#start').onclick = () => submit($('#start'), '/start', {task: task.value.trim()}, () => say('已开始录制。'))
  $('#save').onclick = () => submit($('#save'), '/save', {}, result => {
    say('已保存 ' + result.record.filename)
    report(result.validation)
  })
  $('#discard').onclick = () => {
    if (confirm('确定丢弃当前录制？未保存的数据将无法恢复。'))
      submit($('#discard'), '/discard', {}, () => say('已丢弃本次录制。'))
  }
  automaticButton.onclick = () => {
    const enabled = !state.auto.enabled
    submit(automaticButton, '/auto', {enabled, task: task.value.trim()}, () =>
      say(enabled ? '自动录制已开启。' : '自动录制已关闭。'))
  }
  $('#close').onclick = () => $('dialog').close()
  $('#refresh').onclick = () => refresh(true)
  signal.addEventListener('abort', () => clearTimeout(timer), {once: true})
  await refresh(true)
}
