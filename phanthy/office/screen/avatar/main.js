// The talking character of the avatar_screen card.
//
// stage.html loads this page in an iframe and calls `avatar(message)` with what the card
// relays (see avatar_screen.py): {event: 'config' | 'wake' | 'hearing' | 'user' | 'thinking' |
// 'speaking' | 'audio' | 'audio_end' | 'idle' | 'item'}. The page decides how to show it.
//
// To change the character, replace character.js. It must export
//   createCharacter(canvas) -> { update(timeS, dtS, state, {open, wide}, {eyes, wave}) }
// state: 'idle' | 'listening' | 'thinking' | 'speaking'; open 0..1; wide -1 (round) .. 1 (spread).
import { createCharacter } from './character.js';
import { qrSvg } from './qrcode.js';

const RATE = 16000;
const LEAD_S = 0.12; // schedule speech this far ahead so 100 ms chunks never leave a gap
const STARVED_S = 1.5; // speech whose end marker got lost is over after this much silence
const TEXT_WAIT_MS = 2000; // a caption without sound by then belongs to nothing
const LISTEN_S = 8; // heard somebody but no words followed
const REST_S = 12; // keep the last exchange on screen this long
const THINK_S = 60; // no sign of the turn's end: give up waiting
const NO_REPLY_S = 1.5; // the turn ended; speech may still be on its way
const BEAT_S = 0.166; // speaking pace per character, until the whole utterance has arrived; measured on real replies
const PAUSE_RE = /[，、：；,:;—…]/; // a pause inside a sentence takes two beats
const VISIBLE_ITEMS = 6; // more than this scrolls horizontally across the counter
const ITEM_SCROLL_S = 4; // seconds to advance by one item slot
const HAN_PART_RE = /^\p{Script=Han}{2,}$/u; // the end of a title counts from two Han characters on

const $ = (id) => document.getElementById(id);
const clamp = (v, lo = 0, hi = 1) => Math.min(hi, Math.max(lo, v));

// ── Mouth shape: from the sound alone, so any TTS engine, voice or language works ──────────

function goertzel(x, start, n, freq) {
  const k = 2 * Math.cos((2 * Math.PI * freq) / RATE);
  let a = 0;
  let b = 0;
  for (let i = 0; i < n; i++) {
    const w = 0.5 - 0.5 * Math.cos((2 * Math.PI * i) / n);
    const c = (x[start + i] || 0) * w + k * a - b;
    b = a;
    a = c;
  }
  return (a * a + b * b - k * a * b) / n;
}

function mouthAt(x, center, peak) {
  const n = 640;
  const start = Math.max(0, Math.round(center - n / 2));
  let energy = 0;
  for (let i = 0; i < n; i++) energy += (x[start + i] || 0) ** 2;
  const loud = clamp((Math.sqrt(energy / n) / peak - 0.07) / 0.62);
  if (loud <= 0) return { open: 0, wide: 0 };
  const band = (freqs) => freqs.reduce((sum, f) => sum + goertzel(x, start, n, f), 0) / freqs.length;
  const low = band([260, 340, 420]);
  const high = band([680, 800, 920, 1040]);
  if (band([4500, 5500, 6500]) > (low + high) * 0.6) return { open: 0.12 * loud, wide: 0.55 }; // s, sh
  const jaw = clamp((high / (low + high + 1e-9)) * 1.7);
  const spread = Math.log10((band([1900, 2200, 2500, 2800]) + 1e-9) / (band([600, 760, 920]) + 1e-9));
  return { open: clamp(Math.sqrt(loud) * (0.3 + 0.75 * jaw)), wide: clamp((spread + 1.05) / 0.75, -1, 1) };
}

// ── Speech: one entry per utterance, on a common clock ─────────────────────────────────────

let config = {};
let audio = null; // AudioContext, only when this screen plays the sound itself
let utterances = []; // {start, samples, peak, text, ended}
let nextText = { text: '', at: 0 }; // text that arrived before the first sound of its utterance

const clock = () => (audio ? audio.currentTime : performance.now() / 1000);
const heardAt = () => clock() - (audio ? audio.outputLatency || 0 : (config.mouth_delay_ms || 0) / 1000);
const duration = (u) => u.samples.length / RATE;

function onAudio(base64) {
  const raw = atob(base64);
  const samples = new Float32Array(raw.length >> 1);
  for (let i = 0; i < samples.length; i++) {
    const v = raw.charCodeAt(2 * i) | (raw.charCodeAt(2 * i + 1) << 8);
    samples[i] = (v > 32767 ? v - 65536 : v) / 32768;
  }
  let u = utterances.at(-1);
  if (!u || u.ended) {
    const previousEnd = u ? u.start + duration(u) : 0;
    const text = performance.now() - nextText.at < TEXT_WAIT_MS ? nextText.text : '';
    nextText = { text: '', at: 0 };
    u = { start: Math.max(clock() + LEAD_S, previousEnd), samples: new Float32Array(0), peak: 0.12, text, ended: false };
    utterances.push(u);
    answered = true;
  }
  let at = u.start + duration(u);
  if (at < clock()) {
    // Arrived late: move the utterance so that sound and mouth stay together.
    u.start += clock() + LEAD_S - at;
    at = clock() + LEAD_S;
  }
  if (audio) {
    const buffer = audio.createBuffer(1, samples.length, RATE);
    buffer.copyToChannel(samples, 0);
    const source = audio.createBufferSource();
    source.buffer = buffer;
    source.connect(audio.destination);
    source.start(at);
  }
  const joined = new Float32Array(u.samples.length + samples.length);
  joined.set(u.samples);
  joined.set(samples, u.samples.length);
  u.samples = joined;
  u.lastChunk = clock();
  u.peak = Math.max(u.peak, Math.sqrt(samples.reduce((sum, v) => sum + v * v, 0) / samples.length) * 1.5);
}

function onSpeaking(text) {
  if (!text) return;
  const u = utterances.at(-1);
  if (u && !u.text) {
    u.text = text;
    if (u === shown) showReply(u);
  } else {
    nextText = { text, at: performance.now() };
  }
}

function currentUtterance(now) {
  while (utterances.length) {
    const u = utterances[0];
    const over = now > u.start + duration(u) + 0.12;
    if (!over || !(u.ended || clock() - u.lastChunk > STARVED_S)) return u;
    utterances.shift();
  }
  return null;
}

// ── Picture ────────────────────────────────────────────────────────────────────────────────

let state = 'idle'; // what the character does
let talking = false; // the conversation, not the greeting, is on screen
let answered = true; // whether speech followed what the person said last
let shown = null; // the utterance whose text is on screen
let timer = 0;

function after(seconds, fn) {
  clearTimeout(timer);
  timer = setTimeout(fn, seconds * 1000);
}

function moving(kind, count) {
  const box = document.createElement('div');
  box.className = kind;
  for (let i = 0; i < count; i++) {
    const bar = document.createElement('i');
    if (kind === 'wave') {
      bar.style.animationDelay = `${-((i * 37) % 80) / 100}s`;
      bar.style.animationDuration = `${0.5 + ((i * 29) % 40) / 100}s`;
    }
    box.append(bar);
  }
  return box;
}

function setBot(className, ...content) {
  $('bot').className = className;
  $('bot').replaceChildren(...content);
}

function showUser(text) {
  const bubble = $('user').cloneNode();
  bubble.textContent = text.length > 34 ? `…${text.slice(-33)}` : text;
  $('user').replaceWith(bubble); // a new node, so that it pops in again
}

function greet() {
  clearTimeout(timer);
  state = 'idle';
  talking = false;
  answered = true;
  document.body.classList.remove('talk');
  clearPicks();
  showUser('');
  const title = document.createElement('div');
  title.textContent = config.title || '';
  const subtitle = document.createElement('p');
  subtitle.textContent = config.subtitle || '';
  setBot('hello', title, subtitle);
}

function talk(next) {
  state = next;
  talking = true;
  document.body.classList.add('talk');
}

function listen() {
  if (!answered) return;
  talk('listening');
  showUser('');
  setBot('', moving('wave', 7));
  after(LISTEN_S, greet);
}

function think() {
  after(THINK_S, greet);
  if (state === 'thinking') return;
  talk('thinking');
  setBot('', moving('dots', 3));
}

function rest() {
  state = 'idle';
  if (!shown?.text) setBot('');
  after(REST_S, greet);
}

function showReply(u) {
  shown = u;
  talk('speaking');
  clearTimeout(timer);
  if (!u.text) {
    setBot('', moving('wave', 7));
    return;
  }
  const box = document.createElement('div');
  u.beats = 0;
  u.starts = []; // beat at which each character is spoken
  for (const char of u.text) {
    u.starts.push(u.beats);
    u.beats += PAUSE_RE.test(char) ? 2 : 1;
    const span = document.createElement('span');
    span.textContent = char;
    box.append(span);
  }
  u.lit = 0;
  u.picks = mentions(u.text, config.items);
  u.picked = 0;
  setBot('reply', box);
}

// Light the text up to where the voice is, and keep that line in the middle of three.
function followText(u, now) {
  const spans = $('bot').querySelectorAll('span');
  if (!spans.length) return;
  const total = u.ended ? duration(u) : Math.max(duration(u), u.beats * BEAT_S);
  const heard = ((now - u.start) / total) * u.beats;
  while (u.lit < spans.length && u.starts[u.lit] <= heard) u.lit += 1;
  spans.forEach((span, i) => span.classList.toggle('on', i < u.lit));
  while (u.picks && u.picked < u.picks.length && u.lit >= u.picks[u.picked].at) {
    if (u.picked % VISIBLE_ITEMS === 0) showPicks([u.picks[u.picked].item]); // the row is full: start over
    else appendPick(u.picks[u.picked].item);
    u.picked += 1;
  }
  const box = $('bot').firstChild;
  const line = parseFloat(getComputedStyle(box).lineHeight);
  const current = spans[clamp(u.lit - 1, 0, spans.length - 1)];
  const row = Math.floor((current.getBoundingClientRect().top - box.getBoundingClientRect().top) / line + 0.3);
  const rows = Math.round(box.offsetHeight / line);
  box.style.transform = `translateY(${-clamp(row - 1, 0, Math.max(0, rows - 3)) * line}px)`;
}

function showImage(img, url) {
  img.hidden = !url;
  img.onerror = () => { img.hidden = true; };
  if (url) img.src = url;
  else img.removeAttribute('src');
}

function showItem(item) {
  document.body.classList.toggle('has-item', Boolean(item));
  if (!item) return;
  $('itemTitle').textContent = item.title || '';
  $('itemNote').textContent = item.note || '';
  showImage($('itemImage'), item.image_url);
}

// ── Payment & Order Overlay (driven solely by Agent Core on_order_* hooks) ─────────────────

let activeOrder = null;
let orderTickTimer = 0;

function formatYuan(fen) {
  return `¥${(Number(fen || 0) / 100).toFixed(2)}`;
}

function formatCountdown(sec) {
  const s = Math.max(0, Math.ceil(sec));
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function makeOrderRow(it, showFulfill) {
  const row = document.createElement('div');
  row.className = 'ord-row';
  const left = document.createElement('div');
  left.textContent = `${it.name || ''} ×${Number(it.qty || 1)}`;
  if (showFulfill) {
    const tag = document.createElement('small');
    const fs = it.fulfill_status || 'PENDING';
    if (fs === 'SUCCEEDED') { tag.className = 'ord-tag-ok'; tag.textContent = '已出餐'; }
    else if (fs === 'MAKING') { tag.className = 'ord-tag-warn'; tag.textContent = '制作中'; }
    else if (fs === 'FAILED') { tag.className = 'ord-tag-err'; tag.textContent = '失败将退款'; }
    else { tag.className = 'ord-tag-muted'; tag.textContent = '排队中'; }
    left.append(tag);
  }
  const price = document.createElement('span');
  price.textContent = formatYuan(it.subtotal_fen);
  row.append(left, price);
  return row;
}

function renderOrder(order) {
  const host = $('orderCard');
  if (!host) return;
  document.body.classList.toggle('has-order', Boolean(order));
  if (!order) {
    host.replaceChildren();
    return;
  }

  const nowSec = Date.now() / 1000;
  const st = order.status || 'AWAITING_PAYMENT';
  const awaiting = st === 'AWAITING_PAYMENT' || st === 'PENDING_CHANGE_CONFIRM';
  const hasQr = awaiting && Boolean(order.payment?.qr_code_url);
  const frag = document.createDocumentFragment();

  if (order.is_mock) {
    const mock = document.createElement('div');
    mock.className = 'ord-mock';
    mock.textContent = '测试联调模式（MOCK）— 非真实扣款';
    frag.append(mock);
  }

  const head = document.createElement('div');
  head.className = 'ord-head';
  const merchant = document.createElement('div');
  merchant.className = 'ord-merchant';
  merchant.textContent = `收款商户：${order.merchant_name || 'PhanthyMotus 商户'}`;
  const code = document.createElement('div');
  code.className = 'ord-code';
  code.textContent = `取餐号 ${order.display_code || ''}`;
  head.append(merchant, code);
  frag.append(head);

  if (!hasQr) {
    const banner = document.createElement('div');
    let cls = 'ok';
    let text = '已收到付款 · 正在安排制作';
    if (st === 'FULFILLING' || st === 'DISPATCHING') { cls = 'warn'; text = '付款成功 · 正在为您制作中'; }
    else if (st === 'FULFILLED') { cls = 'ok'; text = '制作完成 · 请凭取餐号取餐'; }
    else if (st === 'PARTIAL_REFUNDED' || st === 'PARTIAL_REFUNDING') {
      cls = 'warn';
      text = `部分制作异常 · 已原路退回 ${formatYuan(order.refunded_fen || 0)}`;
    } else if (st === 'REFUNDED' || st === 'REFUNDING') {
      cls = 'warn';
      text = `已全额原路退款 ${formatYuan(order.refunded_fen || order.paid_fen)}`;
    } else if (st === 'REFUND_MANUAL' || st === 'MANUAL_REVIEW') {
      cls = 'err'; text = '订单异常已转店员处理，请稍候';
    } else if (st === 'CANCELLED' || st === 'EXPIRED' || st === 'CLOSING') {
      cls = 'muted'; text = st === 'EXPIRED' ? '付款已超时，订单已关闭' : '订单已取消';
    }
    banner.className = `ord-banner ${cls}`;
    banner.textContent = text;
    frag.append(banner);
  }

  const body = document.createElement('div');
  body.className = hasQr ? 'ord-body' : 'ord-body single';

  const leftCol = document.createElement('div');
  const itemsEl = document.createElement('div');
  itemsEl.className = 'ord-items';
  for (const it of (order.items || [])) itemsEl.append(makeOrderRow(it, !awaiting));
  const totalBar = document.createElement('div');
  totalBar.className = 'ord-total';
  const tLbl = document.createElement('span');
  tLbl.className = 'ord-total-lbl';
  tLbl.textContent = awaiting ? '应付金额' : '实付金额';
  const tVal = document.createElement('span');
  tVal.className = 'ord-total-val';
  tVal.textContent = formatYuan(awaiting ? order.total_fen : (order.paid_fen || order.total_fen));
  totalBar.append(tLbl, tVal);
  leftCol.append(itemsEl, totalBar);
  body.append(leftCol);

  if (hasQr) {
    const qrCol = document.createElement('div');
    qrCol.className = 'ord-qr-col';
    const isConfirm = st === 'PENDING_CHANGE_CONFIRM' && Boolean(order.pending_change);
    const qrBox = document.createElement('div');
    qrBox.className = isConfirm ? 'ord-qr-box masked' : 'ord-qr-box';
    try {
      if (order.payment.qr_render_mode === 'image_url' && /^https:\/\//i.test(order.payment.qr_code_url)) {
        // Direct PNG/image QR from vendor cloud (e.g. QarmBot/inCafe /qrcode.png) — NEVER double-encode!
        const img = document.createElement('img');
        img.className = 'ord-qr-img';
        img.src = order.payment.qr_code_url;
        img.alt = '付款二维码';
        img.referrerPolicy = 'no-referrer';
        img.style.width = '100%';
        img.style.height = '100%';
        img.style.objectFit = 'contain';
        img.style.display = 'block';
        qrBox.replaceChildren(img);
      } else {
        qrBox.innerHTML = qrSvg(order.payment.qr_code_url, { margin: 2, color: '#3a1a0c', background: '#ffffff' });
      }
    } catch {
      qrBox.textContent = '二维码生成失败';
    }
    if (isConfirm) {
      const mask = document.createElement('div');
      mask.className = 'ord-qr-mask';
      const title = document.createElement('b');
      title.textContent = '请先语音确认，暂勿扫码';
      const desc = document.createElement('span');
      desc.textContent = order.pending_change.summary_text || '正在等待您的改单或取消确认';
      const cRemain = Math.max(0, (order.pending_change.expires_at || nowSec) - nowSec);
      const timerEl = document.createElement('em');
      timerEl.textContent = `请说「确认」或「取消」 · ${Math.ceil(cRemain)}s`;
      mask.append(title, desc, timerEl);
      qrBox.append(mask);
    }
    const cap = document.createElement('div');
    cap.className = 'ord-qr-cap';
    cap.textContent = `${order.payment.provider_label || '请扫码付款'} · 付完自动制作`;
    const payRemain = Math.max(0, (order.payment.expires_at || order.expires_at || nowSec) - nowSec);
    const timerBadge = document.createElement('div');
    timerBadge.className = 'ord-timer';
    timerBadge.textContent = `剩余 ${formatCountdown(payRemain)}`;
    qrCol.append(qrBox, cap, timerBadge);
    body.append(qrCol);
  }

  frag.append(body);
  host.replaceChildren(frag);
}

function showOrder(order) {
  activeOrder = order || null;
  clearInterval(orderTickTimer);
  renderOrder(activeOrder);
  if (activeOrder && (activeOrder.status === 'AWAITING_PAYMENT' || activeOrder.status === 'PENDING_CHANGE_CONFIRM')) {
    orderTickTimer = setInterval(() => { if (activeOrder) renderOrder(activeOrder); }, 1000);
  }
}

// Items named in the text -> [{ item, at }], `at` = characters spoken once the name is complete.
// Besides full names, the end of a title counts: it says what kind of thing it is, so "latte" finds
// every latte, while "rose" alone is only a flavour. If one of that kind is named, only that is meant.
// In a list that shares its ending ("tulip, heart and leaf latte") the start of one title is a name too.
function mentions(text, items = []) {
  const chars = [...(text || '')].map((c) => c.toLowerCase());
  const titled = items.map((item) => ({ item, title: item.title.toLowerCase() }));
  const longest = Math.max(0, ...titled.map(({ title }) => title.length));
  const found = new Map(); // words of the text -> { at, hits, name }
  const named = new Set(); // items the text names one by one
  for (let i = 0; i < chars.length;) {
    let part = '';
    let hits = [];
    let name = false;
    let n = Math.min(longest, chars.length - i);
    for (; n > 0 && !hits.length; n--) {
      part = chars.slice(i, i + n).join('');
      hits = titled.filter(({ title }) => title === part);
      if (!hits.length && HAN_PART_RE.test(part) && /[、和或]/.test(chars[i + n])) {
        hits = titled.filter(({ title }) => title.startsWith(part));
        if (hits.length > 1) hits = [];
      }
      name = hits.length > 0;
      if (!name && HAN_PART_RE.test(part)) hits = titled.filter(({ title }) => title.endsWith(part));
    }
    i += hits.length ? n + 1 : 1; // the loop has already stepped past the match
    if (name) hits.forEach(({ item }) => named.add(item));
    if (hits.length && !found.has(part)) found.set(part, { at: i, hits, name });
  }
  const groups = [...found.values()].filter(({ hits, name }) => name || !hits.some(({ item }) => named.has(item)));
  const quota = Math.max(1, Math.floor(VISIBLE_ITEMS / groups.length));
  const picks = [];
  for (const { at, hits } of groups) {
    const noted = hits.filter(({ item }) => item.note && text.includes(item.note)); // "hot", "iced"
    const fresh = (noted.length ? noted : hits).filter(({ item }) => !picks.some((p) => p.item === item));
    fresh.sort((a, b) => a.title.length - b.title.length);
    picks.push(...fresh.slice(0, quota).map(({ item }) => ({ item, at })));
  }
  return picks;
}

function clearPicks() {
  $('picks').replaceChildren();
  document.body.classList.remove('has-picks');
}

function showPicks(items) {
  $('picks').replaceChildren(...items.map(makeItemCell));
  document.body.classList.toggle('has-picks', items.length > 0);
}

function appendPick(item) {
  $('picks').append(makeItemCell(item));
  document.body.classList.add('has-picks');
}

function makeItemCell(item) {
  const cell = document.createElement('div');
  cell.className = 'item';
  const img = new Image();
  const title = document.createElement('span');
  const note = document.createElement('small');
  showImage(img, item.image_url);
  title.textContent = item.title || '';
  note.textContent = item.note || '';
  cell.append(img, title, note);
  return cell;
}

function configure(scene) {
  config = scene;
  $('brand').textContent = scene.brand || '';
  const items = scene.items || [];
  const box = $('items');
  const scrolling = items.length > VISIBLE_ITEMS;
  box.classList.toggle('scroll', scrolling);
  if (scrolling) {
    // Duplicate the row inside an inner track so -50% wraps seamlessly without colliding with #items' hide transform.
    const track = document.createElement('div');
    track.className = 'track';
    track.style.setProperty('--scroll-s', `${items.length * ITEM_SCROLL_S}s`);
    const first = document.createElement('div');
    first.className = 'group';
    first.append(...items.map(makeItemCell));
    const copy = document.createElement('div');
    copy.className = 'group';
    copy.setAttribute('aria-hidden', 'true');
    copy.append(...items.map(makeItemCell));
    track.append(first, copy);
    box.replaceChildren(track);
  } else {
    box.replaceChildren(...items.map(makeItemCell));
  }
  showItem(scene.item);
  showOrder(scene.order);
  audio?.close();
  audio = scene.play_sound ? new AudioContext({ sampleRate: RATE }) : null;
  utterances = [];
  greet();
}

const handlers = {
  config: (m) => configure(m.scene || {}),
  wake: () => { if (!shown) listen(); },
  // Voice activity alone also means passers-by: it only counts inside a conversation, and
  // does not prolong the listening, or a noisy place would never get back to the greeting.
  hearing: () => { if (talking && !shown && state !== 'listening') listen(); },
  user: (m) => {
    answered = false;
    showUser(m.text);
    const picked = mentions(m.text, config.items);
    if (picked.length) showPicks(picked.slice(0, VISIBLE_ITEMS).map((p) => p.item));
    if (!shown) think();
  },
  // Turns also start on sensor data; only one that follows a person is worth showing.
  thinking: () => { if (talking && !shown && state !== 'idle') think(); },
  speaking: (m) => onSpeaking(m.text),
  audio: (m) => onAudio(m.pcm),
  audio_end: () => { const u = utterances.at(-1); if (u) u.ended = true; },
  idle: () => {
    if (shown || state !== 'thinking') return;
    after(NO_REPLY_S, () => { answered = true; rest(); });
  },
  item: (m) => showItem(m.item),
  order: (m) => showOrder(m.order),
};

window.avatar = (message) => handlers[message.event]?.(message);

const character = createCharacter($('character'));
const mouth = { open: 0, wide: 0 };
let last = performance.now();

function frame(nowMs) {
  const dt = Math.min(0.05, (nowMs - last) / 1000);
  last = nowMs;
  const now = heardAt();
  const u = currentUtterance(now);
  let target = { open: 0, wide: 0 };
  if (u && now >= u.start) {
    if (u !== shown) showReply(u);
    target = mouthAt(u.samples, (now - u.start + 0.03) * RATE, u.peak);
    followText(u, now);
  } else if (!u && shown) {
    if (answered) rest();
    else think(); // the person spoke meanwhile and is still waiting
    shown = null;
  }
  const speed = dt * 60;
  mouth.open += (target.open - mouth.open) * Math.min(1, (target.open > mouth.open ? 0.55 : 0.36) * speed);
  mouth.wide += (target.wide - mouth.wide) * Math.min(1, 0.35 * speed);
  const t = nowMs / 1000;
  const greeting = !talking && t % 5.2;
  character.update(t, dt, state, mouth, {
    eyes: greeting !== false && greeting < 1.5 ? 'wink' : 'bar',
    wave: greeting !== false && greeting < 1.9,
  });
  window.avatarState = { state, talking, mouth: { ...mouth }, speaking: Boolean(shown), orderStatus: activeOrder?.status || null }; // for tests
  requestAnimationFrame(frame);
}

configure({});
requestAnimationFrame(frame);
