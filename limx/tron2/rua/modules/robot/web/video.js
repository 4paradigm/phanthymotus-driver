// Paired mode consumes a single hardware-timestamped pair per view.
// RGB-only mode uses the vendor's independent, higher-rate MJPEG relay.
export function startVideo(root, signal, cameras, toast) {
  const $ = sel => root.querySelector(sel)
  const dialog = $('#zoom')
  const big = $('#big')
  const note = $('#zoom pre')
  const views = cameras.map(({key,title})=>({
    key,title,img:$('#cam-img-'+key), ph:$('#cam-ph-'+key), meta:$('#cam-meta-'+key),
    canvas:$('#dep-'+key), read:$('#read-'+key)
  }))
  let mode='pair', prefs, session, focus, limit=1500
  const palette = new Uint8ClampedArray(65536*4)
  function colorize() {
    limit=Number($('#range').value)
    const stops=[[235,70,43],[255,208,62],[45,221,165],[37,151,230],[44,40,124]]
    for(let i=1;i<65536;i++){
      const t=Math.min(4,i*4/limit), n=Math.min(3,Math.floor(t))
      for(let k=0;k<3;k++) palette[4*i+k]=stops[n][k]+(stops[n+1][k]-stops[n][k])*(t-n)
      palette[4*i+3]=255
    }
    for(const v of views) if(v.depth) draw(v)
  }
  function draw(v) {
    const ctx=v.canvas.getContext('2d')
    const pixels=v.pixels ||= ctx.createImageData(640,480)
    const src=new Uint32Array(palette.buffer), dst=new Uint32Array(pixels.data.buffer)
    for(let i=0;i<dst.length;i++) dst[i]=src[v.depth[i]]
    ctx.putImageData(pixels,0,0)
    if(focus===v && big.firstChild?.tagName==='CANVAS')
      big.firstChild.getContext('2d').drawImage(v.canvas,0,0)
    if(v.point) measure(v,...v.point)
  }
  function measure(v,x,y){
    v.point=[x,y]
    const z=v.depth?.[y*640+x]
    v.read.textContent='('+x+', '+y+') · '+(z?z+' mm':'无有效深度')+' · '+v.skew
    if(focus===v) note.textContent=v.read.textContent
  }
  function wire(canvas,v){
    canvas.onpointermove=e=>{
      if(!v.depth) return
      const box=canvas.getBoundingClientRect()
      measure(v,Math.min(639,Math.max(0,Math.floor((e.clientX-box.left)*640/box.width))),
        Math.min(479,Math.max(0,Math.floor((e.clientY-box.top)*480/box.height))))
    }
  }
  function show(title,v){
    focus=v
    big.replaceChildren()
    note.textContent=''
    $('#zoom strong').textContent=title
    dialog.showModal()
  }
  $('#zoom button').onclick=()=>dialog.close()
  dialog.onclose=()=>{focus=null; big.replaceChildren()}
  $('#info').onclick=async()=>{
    show('相机参数 · 实时状态及标定数据',null)
    try {
      const r=await fetch('/api/robot/rgbd/info',{signal})
      const info=await r.json()
      if(!focus) note.textContent=JSON.stringify(info,null,2)
    } catch {note.textContent='读取失败'}
  }
  for(const v of views){
    wire(v.canvas,v)
    v.canvas.onclick=e=>{
      if(!v.depth) return
      v.canvas.onpointermove(e)
      show(v.title+' · 深度 640 × 480',v)
      const canvas=v.canvas.cloneNode()
      big.append(canvas)
      wire(canvas,v)
      draw(v)
    }
    v.img.parentElement.onclick=()=>{
      if(!v.url) return
      show(v.title+' · RGB',v)
      big.append(v.img.cloneNode())
    }
  }
  function clear(v,label) {
    if(v.url) URL.revokeObjectURL(v.url)
    v.url=null; v.depth=null
    v.img.removeAttribute('src')
    v.img.hidden=true; v.ph.hidden=false
    v.ph.querySelector('span').textContent=label
    v.read.textContent=label
    v.canvas.getContext('2d').clearRect(0,0,640,480)
    v.meta.textContent='—'
    if(focus===v) dialog.close()
  }
  function paint(v,jpeg) {
    const old=v.url
    v.url=URL.createObjectURL(jpeg)
    v.img.src=v.url; v.img.hidden=false; v.ph.hidden=true
    if(focus===v && big.firstChild?.tagName==='IMG') big.firstChild.src=v.url
    if(old) URL.revokeObjectURL(old)
  }
  async function pair(v,scope,fps) {
    while(!scope.aborted) {
      const start=performance.now()
      let delay=1000/fps
      try {
        const r=await fetch('/api/robot/rgbd/'+v.key+'/pair',{signal:AbortSignal.any([scope,AbortSignal.timeout(3500)])})
        if(!r.ok) throw Error()
        const blob=await r.blob()
        const split=Number(r.headers.get('X-RGB-Length'))
        const stream=blob.slice(split).stream().pipeThrough(new DecompressionStream('deflate'))
        const raw=await new Response(stream).arrayBuffer()
        if(raw.byteLength!==614400) throw Error()
        if(scope.aborted) return
        const skew=BigInt(r.headers.get('X-RGB-Ns'))-BigInt(r.headers.get('X-Depth-Ns'))
        v.skew='同步差 '+Math.abs(Number(skew)/1e6).toFixed(2)+' ms'
        v.read.textContent='640 × 480 · '+v.skew
        v.depth=new Uint16Array(raw)
        draw(v)
        if(mode==='pair') paint(v,blob.slice(0,split,'image/jpeg'))
        v.meta.textContent=r.headers.get('X-Age-Ms')+' ms 前'
      } catch {
        if(scope.aborted) return
        clear(v,'等待 RGBD · 可切换 RGB 独立流')
        delay=700
      }
      await new Promise(resolve=>setTimeout(resolve,Math.max(5,delay-(performance.now()-start))))
    }
  }
  function rgb(scope,fps,scale) {
    if(scope.aborted) return
    const url=new URL('/api/robot/cameras/ws',location.href)
    url.protocol=location.protocol==='https:'?'wss:':'ws:'
    url.search=new URLSearchParams({fps,scale})
    const ws=new WebSocket(url)
    ws.binaryType='arraybuffer'
    const stop=()=>ws.close()
    scope.addEventListener('abort',stop,{once:true})
    ws.onmessage=({data})=>{
      if(scope.aborted||typeof data==='string') return
      const header=new DataView(data),v=views[header.getUint8(2)]
      if(!v) return
      paint(v,new Blob([data.slice(12)],{type:'image/jpeg'}))
      v.meta.textContent=header.getUint16(4)+'×'+header.getUint16(6)
      v.last=performance.now()
    }
    const stale=setInterval(()=>{
      for(const v of views) if(v.url && performance.now()-v.last>3000) clear(v,'等待新帧')
    },1000)
    ws.onclose=()=>{
      clearInterval(stale)
      scope.removeEventListener('abort',stop)
      if(scope.aborted) return
      views.forEach(v=>clear(v,'重连中…'))
      setTimeout(()=>rgb(scope,fps,scale),1200)
    }
  }
  function configure(fps,scale,paused){
    prefs=[fps,scale,paused]
    session?.abort()
    session=new AbortController()
    $('#ruler').hidden=mode==='rgb'
    $('#cam-scale-seg').parentElement.hidden=mode!=='rgb'
    for(const v of views) {
      clear(v,paused?'已暂停':'连接中…')
      v.canvas.hidden=v.read.hidden=mode==='rgb'
      v.img.parentElement.hidden=mode==='depth'
    }
    if(paused||signal.aborted) return
    if(mode==='rgb') rgb(session.signal,fps,scale)
    else for(const v of views) pair(v,session.signal,fps==='native'?15:Number(fps))
  }
  for(const b of root.querySelectorAll('#mode button')) b.onclick=()=>{
    $('#mode .active').classList.remove('active')
    b.classList.add('active')
    mode=b.dataset.val
    configure(...prefs)
  }
  $('#range').onchange=colorize
  colorize()
  signal.addEventListener('abort',()=>{
    session?.abort()
    for(const v of views) clear(v,'')
  },{once:true})
  return {configure}
}
