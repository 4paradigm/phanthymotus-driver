"""Run with CHROME_BINARY set to a local Chromium executable. No server or robot."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


CHROME = os.getenv("CHROME_BINARY") or os.getenv("PLAYWRIGHT_CHROMIUM_EXECUTABLE")
PAGE = Path(__file__).resolve().parents[1] / "screen_media.html"

POLICY = """<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data: blob:; connect-src 'none'; form-action 'none'; base-uri 'none'"><title>RUNNING</title>"""
CHECK = """
<script>
(async () => {
  function check(ok, detail) { if (!ok) throw Error(detail); }
  const expected = EXPECT_MP4, trace = [], channel = new MessageChannel();
  const pendingReply = {state:'pending', submission_id:'screen-22'};
  const accepted = {...pendingReply, state:'accepted', accepted:true, request_id:88, response_code:0};
  // An empty reply queue acknowledges the initial info call. A null reply models a lost response.
  const replies = [];
  channel.port1.onmessage = ({data}) => {
    check(JSON.stringify(data).length <= 40000, 'Core request limit');
    trace.push({...data.args, time:performance.now()});
    const result = replies.length ? replies.shift() : {};
    if (result) channel.port1.postMessage({id:data.id, result});
  };
  window.postMessage({protocol:'motus.workbench/1'}, '*', [channel.port2]);
  async function finish(button, ...responses) {
    replies.push(...responses);
    if (button) $(button).click();
    while ($('info').disabled) await new Promise(resolve => setTimeout(resolve, 20));
    check(!replies.length, 'missing requests');
    return $('status').textContent;
  }
  async function poll(action, response) {
    trace.length = 0;
    const result = finish('send', pendingReply, pendingReply, response);
    $('send').click();  // A double click must not submit twice.
    const text = await result;
    check(trace.length===3 && trace[0].action===action &&
      trace.slice(1).every((v,i) => v.action==='info' && v.submission_id==='screen-22' && !('action_id' in v) &&
                                    v.time-trace[i].time>=395), 'poll sequence');
    return text;
  }
  async function select(blob) {
    const dt = new DataTransfer();
    dt.items.add(new File([blob], 'local.jpg', {type:'image/jpeg'}));
    $('file').files = dt.files;
    // Keep Chrome's virtual clock ticking during asynchronous decoding.
    const tick = setInterval(() => {}, 50);
    try { await $('file').onchange(); } finally { clearInterval(tick); }
  }
  function sample(width, height, noisy=false) {
    const canvas = document.createElement('canvas');
    canvas.width=width; canvas.height=height;
    const c = canvas.getContext('2d', {alpha:false});
    if (noisy) {
      const pixels = c.createImageData(width,height);
      // A deterministic texture triggers the workbench JPEG size fallback.
      for (let i=0; i<pixels.data.length; i++)
        pixels.data[i] = i%4===3 ? 255 : (Math.imul(i, 1664525) >>> 16) & 255;
      c.putImageData(pixels,0,0);
    }
    const raw = atob(canvas.toDataURL().split(',')[1]);
    return new Blob([Uint8Array.from(raw, c => c.charCodeAt(0))]);
  }
  await finish();
  check(trace[0].action==='info', 'connection');
  check($('video-label').textContent === (expected ? 'MP4 兼容模式' : '原生图片模式'), 'mode label');
  check($('timing').hidden===!expected && $('animation').hidden===!expected, 'mode controls');
  $('duration').value = 7;
  $('animate').checked = true;
  shapes.push({type:'line',points:[[2,2],[90,90]],color:'#aaaaaa',width:8});
  const draft = JSON.stringify(shapes);
  $('image-tab').click();
  check($('animation').hidden && $('send').disabled, 'empty image selection');
  await select(sample(40,30));
  check($('picture').src.startsWith('data:image/png;base64,'), 'small PNG preview');
  await select(sample(800,480,true));
  check(trace.length===1 && !$('send').disabled && !$('picture').hidden, 'preview without sending');
  check($('file-hint').textContent.includes('JPEG'), 'expected recompression');
  const receipt = await poll('show_drawing', accepted);
  check(receipt.includes('#88') && receipt.includes('code=0') && receipt.includes('请目视确认'), 'receipt');
  const image = trace[0];
  check(image._screen_poll===true && image.image_base64===$('picture').src.split(',')[1], 'preview');
  check(image.duration_sec===(expected?7:undefined) && !('animate' in image), 'image args');
  for (const bad of ['not an image',new Uint8Array(2097153),sample(2001,2000)]) {
    await select(bad);
    check($('send').disabled && $('picture').hidden, 'invalid image retained');
  }
  $('draw-tab').click();
  if (expected) {
    for (const seconds of [0,1.5,11]) {
      $('duration').value = seconds;
      $('send').click();
      check(!$('info').disabled && trace.length===3, 'invalid duration sent');
    }
    $('duration').value = 7;
  }
  const failure = await poll('draw', {...pendingReply,state:'rejected',message:'Fixture rejected',response_code:5});
  check(failure.includes('Fixture rejected') && failure.includes('code=5'), 'terminal error');
  const draw = trace[0];
  check(draw._screen_poll===true && draw.drawing===draft, 'drawing changed');
  check(draw.duration_sec===(expected?7:undefined) && draw.animate===(expected?true:undefined), 'draw args');
  const mismatch = await finish('send', pendingReply, {...accepted, submission_id:'other'});
  check(mismatch.includes('编号不匹配'), 'unrelated receipt');
  check((await finish('info', {state:'error', message:'已过期'})).includes('已过期'), 'expired receipt');
  check((await finish('send', {state:'pending', action_id:'acp'})).includes('缺少请求编号'), 'unexpected ACP');
  trace.length = 0;
  const timeout = await finish('send', pendingReply, null);
  check(timeout.includes('结果未知') && timeout.includes('未自动重发'), 'unknown outcome');
  const elapsed = performance.now()-trace[0].time;
  check(elapsed>=29900 && elapsed<=30100 && trace.length===2, 'bounded poll deadline');
  check((await finish('info', accepted)).includes('#88') && trace[2].action==='info' &&
        trace[2].submission_id==='screen-22', 'manual lookup after timeout');
  const last_request = {card:'screen_media',action:'draw',state:'rejected',
    request_id:66,response_code:5,response_status:2,response_reason:38,message:'Fixture rejection'};
  const speech_effect = {enabled:true, active:true, showing:'on_thinking',
    hooks:['on_kws_wakeup','on_hearing','on_thinking','on_speaking','on_error','on_idle']};
  const summary = await finish('reset', {last_request, speech_effect});
  check(trace.at(-1).action==='reset', 'reset');
  for (const text of ['Fixture rejection','#66','code=5','status=2','reason=38','当前状态为思考',
                      '唤醒、聆听、思考、说话、报错、空闲']) check(summary.includes(text), text);
  document.title = 'PASS';
})().catch(e => document.title = 'FAIL '+e.message);
</script>
"""


@unittest.skipUnless(CHROME, "set CHROME_BINARY for an offline browser test")
class ScreenWorkbenchTest(unittest.TestCase):
    def test_workbench(self):
        for mode in ("image", "mp4"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                page = PAGE.read_text(encoding="utf-8").replace("__Q1_SCREEN_MODE__", mode)
                checks = CHECK.replace("EXPECT_MP4", str(mode == "mp4").lower())
                fixture = Path(tmp) / "host.html"
                fixture.write_text(POLICY + page + checks, encoding="utf-8")
                run = subprocess.run([CHROME, "--headless", "--disable-background-networking",
                                      "--no-first-run", "--no-default-browser-check",
                                      f"--user-data-dir={tmp}/profile", "--virtual-time-budget=180000",
                                      "--dump-dom", fixture.as_uri()],
                                     capture_output=True, timeout=30, check=True)
                self.assertIn(b"<title>PASS</title>", run.stdout[:500])


if __name__ == "__main__":
    unittest.main()
