const nav = document.querySelector('nav')
const main = document.querySelector('main')
const notice = document.querySelector('#notice')
let tabs = [], previous, version = 0

async function show() {
  const tab = tabs.find(t => t.id === location.hash.slice(1)) || tabs[0]
  if (!tab) { notice.textContent = '尚未安装子系统'; return }
  const token = ++version
  previous?.abort()
  const lifecycle = previous = new AbortController()
  main.replaceChildren()
  notice.hidden = false
  notice.textContent = '正在加载…'
  document.title = tab.label + ' · RUA'
  for (const a of nav.children) {
    if (a.hash === '#' + tab.id) a.setAttribute('aria-current', 'page')
    else a.removeAttribute('aria-current')
  }
  try {
    const {mount} = await import(tab.entry)
    if (token !== version) return
    const host = document.createElement('section')
    main.append(host)
    await mount(host.attachShadow({mode: 'open'}), lifecycle.signal)
    if (token === version) notice.hidden = true
  } catch {
    if (token === version) notice.textContent = '页面加载失败，请刷新重试。'
  }
}

try {
  tabs = (await (await fetch('/api/modules')).json()).modules
  for (const tab of tabs) {
    const a = document.createElement('a')
    a.href = '#' + tab.id
    a.textContent = tab.label
    nav.append(a)
  }
  addEventListener('hashchange', show)
  await show()
} catch { notice.textContent = '服务暂时不可用，请刷新重试。' }
