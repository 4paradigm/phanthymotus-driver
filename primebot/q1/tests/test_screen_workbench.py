"""Run with CHROME_BINARY set to a local Chromium executable. No server or robot."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


CHROME = os.getenv("CHROME_BINARY") or os.getenv("PLAYWRIGHT_CHROMIUM_EXECUTABLE")
PAGE = Path(__file__).resolve().parents[1] / "screen_media.html"

# Loop back Core's MessagePort protocol under the same 40,000-character cap.
HOST = """
<meta charset="utf-8"><title>RUNNING</title>
<script>
  onload = () => {
    const channel = new MessageChannel();
    channel.port1.onmessage = ({data}) => {
      if (JSON.stringify(data).length > 40000) throw Error('request too large');
      if (data.args.action==='reset') {
        const last_request = {card:'screen_media',action:'draw',state:'rejected',
          request_id:66,response_code:5,response_status:2,response_reason:38,message:'Fixture rejection'};
        const speech_effect = {enabled:true, active:true, showing:'on_thinking',
          hooks:['on_kws_wakeup','on_hearing','on_thinking','on_speaking','on_error','on_idle']};
        channel.port1.postMessage({id:data.id, result:{last_request,speech_effect}});
        return;
      }
      channel.port1.postMessage({id:data.id, result:{message:JSON.stringify(data.args)}});
    };
    window.postMessage({protocol:'motus.workbench/1'}, '*', [channel.port2]);
  };
</script>
"""
POLICY = """<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data: blob:; connect-src 'none'; form-action 'none'; base-uri 'none'">"""
CHECK = """
<script>
(async () => {
  function check(ok, detail) { if (!ok) throw Error(detail); }
  async function result() {
    while ($('info').disabled) await new Promise(resolve => setTimeout(resolve, 20));
    return JSON.parse($('status').textContent);
  }
  async function select(blob) {
    const dt = new DataTransfer();
    dt.items.add(new File([blob], 'local.jpg', {type:'image/jpeg'}));
    $('file').files = dt.files;
    await $('file').onchange();
  }
  function sample(width, height, noisy=false) {
    const canvas = document.createElement('canvas');
    canvas.width=width; canvas.height=height;
    const c = canvas.getContext('2d', {alpha:false});
    if (noisy) {
      const pixels = c.createImageData(width,height);
      let seed = 1;
      for (let i=0; i<pixels.data.length; i++) {
        seed = (Math.imul(seed,1664525) + 1013904223) | 0;
        pixels.data[i] = i%4===3 ? 255 : seed >>> 24;
      }
      c.putImageData(pixels,0,0);
    }
    const raw = atob(canvas.toDataURL().split(',')[1]);
    return new Blob([Uint8Array.from(raw, c => c.charCodeAt(0))]);
  }
  const expected = EXPECT_MP4;
  check((await result()).action==='info', 'connection');
  check($('video-label').textContent === (expected ? 'MP4 兼容模式' : '原生图片模式'), 'active delivery mode');
  check($('timing').hidden===!expected && $('animation').hidden===!expected, 'mode');
  $('duration').value = 7;
  $('animate').checked = true;
  shapes.push({type:'line',points:[[2,2],[90,90]],color:'#aaaaaa',width:8});
  const draft = JSON.stringify(shapes);
  $('image-tab').click();
  check($('animation').hidden && $('send').disabled, 'empty image selection');
  await select(sample(40,30));
  check($('picture').src.startsWith('data:image/png;base64,'), 'small PNG preview');
  await select(sample(800,480,true));
  check(!$('send').disabled && !$('picture').hidden, $('file-hint').textContent);
  check($('file-hint').textContent.includes('JPEG'), 'expected recompression');
  check((await result()).action==='info', 'selection must not send');
  $('send').click();
  const image = await result();
  check(image.action==='show_drawing' && image.image_base64===$('picture').src.split(',')[1], 'preview');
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
      check((await result()).action==='show_drawing', 'invalid duration sent');
    }
    $('duration').value = 7;
  }
  $('send').click();
  const draw = await result();
  check(draw.action==='draw' && draw.drawing===draft, 'drawing changed');
  check(draw.duration_sec===(expected?7:undefined) && draw.animate===(expected?true:undefined), 'draw args');
  $('reset').click();
  while ($('info').disabled) await new Promise(resolve => setTimeout(resolve, 20));
  for (const text of ['Fixture rejection','#66','code=5','status=2','reason=38','当前状态为思考',
                      '唤醒、聆听、思考、说话、报错、空闲']) {
    check($('status').textContent.includes(text), 'missing reply details');
  }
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
                fixture.write_text(POLICY + HOST + page + checks, encoding="utf-8")
                run = subprocess.run([CHROME, "--headless", "--disable-background-networking",
                                      "--no-first-run", "--no-default-browser-check",
                                      f"--user-data-dir={tmp}/profile", "--virtual-time-budget=180000",
                                      "--dump-dom", fixture.as_uri()],
                                     capture_output=True, timeout=30, check=True)
                self.assertIn(b"<title>PASS</title>", run.stdout[:500])


if __name__ == "__main__":
    unittest.main()
