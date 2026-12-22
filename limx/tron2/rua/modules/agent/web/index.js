export async function mount(root,signal){
  root.innerHTML=`<link rel="stylesheet" href="/tabs/agent/style.css">
  <div class="layout"><aside><button class="primary" id="new">＋ 新建对话</button><div id="list"></div></aside>
  <main><header><div class="grow"><div id="title">RUA</div><small id="model"></small></div>
  <button id="edit">对话设置</button><button id="context">上下文</button><button id="compact">压缩</button></header>
  <div id="feed"><div id="log"></div><div class="text" id="draft"></div></div>
  <div id="approve" hidden><strong>确认执行此动作？</strong><pre></pre><div class="row">
  <input class="grow" placeholder="可填写拒绝原因"><button id="reject">拒绝</button><button id="ok" class="primary">批准执行</button></div></div>
  <footer><div class="row"><span class="grow" id="phase"></span><span id="stats"></span></div>
  <div role="alert" class="error"></div>
  <textarea id="message" maxlength="8000" placeholder="输入任务或继续对话，Enter 发送，Shift + Enter 换行"></textarea>
  <div class="row"><select id="mode" aria-label="执行模式"><option value="readonly">只读观察</option><option value="confirm">单步确认</option><option value="auto">自动执行</option></select>
  <span class="grow" id="hint"></span><button id="stop" hidden>停止执行</button><button id="send" class="primary">发送</button></div></footer>
  </main></div><dialog><div class="row"><strong class="grow"></strong><button id="close">关闭</button></div><div id="body"></div></dialog>`
  const $=s=>root.querySelector(s), feed=$('#feed'), mode=$('#mode'), dialog=$('dialog')
  let state, cid, conv, rev=0, pending, sending=false
  function el(parent,name,text,cls){
    const e=document.createElement(name)
    if(text!=null)e.textContent=text
    if(cls)e.className=cls
    parent.append(e)
    return e
  }
  const json=x=>JSON.stringify(x,null,2)
  function error(e){if(!signal.aborted)$('.error').textContent=e.message||e}
  async function api(path,method='GET',body){
    const opts={method,signal,headers:{}}
    if(body!==undefined){
      opts.headers['Content-Type']='application/json'
      opts.body=JSON.stringify(body)
    }
    const r=await fetch('/api/agent'+path,opts)
    const data=await r.json()
    if(!r.ok)throw Error(data.detail||'操作失败')
    return data
  }
  const path=()=>'/conversations/'+cid
  function popup(title){
    $('dialog strong').textContent=title
    $('#body').replaceChildren()
    dialog.showModal()
    return $('#body')
  }
  $('#close').onclick=()=>dialog.close()
  function detail(parent,title,v){
    const d=el(parent,'details')
    el(d,'summary',title)
    el(d,'pre',json(v))
  }
  function img(parent,b){
    const i=el(parent,'img')
    i.src=b.url
    i.alt=i.title=b.label||({left_wrist:'左腕',head:'头部',right_wrist:'右腕'}[b.camera]||b.camera)
    i.onclick=()=>popup(i.alt).append(i.cloneNode())
  }
  function render(rows){
    const log=$('#log')
    log.replaceChildren()
    if(!rows.length){
      const welcome=el(log,'div')
      welcome.id='empty'
      el(welcome,'h2','开始一次机器人任务')
      el(welcome,'div','可以先用只读观察了解桌面，再选择单步确认或自动执行。')
    }
    if(conv?.summary)detail(log,'已压缩至消息 '+conv.summary_up_to_seq,conv.summary)
    const labels={verified:'通过',failed:'未通过',unknown:'未确认'}
    let lastAction
    for(const m of rows){
      const tool=m.blocks.find(b=>b.type==='tool_result')
      const card=el(log,'article',null,tool?(tool.is_error?'failed':'tool'):m.role)
      const role=tool?'工具 · '+tool.tool_name:m.role==='user'?'用户':m.usage?.model||'模型'
      const seconds=m.elapsed_s||tool?.elapsed_s
      el(card,'small',role+'　'+new Date(m.created_at*1000).toLocaleTimeString()+(seconds?'　'+seconds+' s':''))
      for(const b of m.blocks){
        if(b.type==='text')el(card,'div',b.text,'text')
        if(b.type==='image_ref')img(card,b)
        if(b.type==='robot_state')detail(card,'机器人状态',b.state)
        if(b.type==='tool_use')detail(card,'调用 '+b.name,b.input)
        if(b.type==='tool_result'){
          el(card,'div',b.result.message||b.result.status,'text')
          if(b.verification){
            const {status,reason}=b.verification
            lastAction={turn:m.turn_index,tool:b.tool_name,status}
            el(card,'div','动作验收'+labels[status]+' · '+reason,'check '+status)
          }
          detail(card,'回执 · '+b.result.status,b.result)
          if(b.post_state)detail(card,'动作后状态',b.post_state)
          for(const f of b.images||[])img(card,f)
        }
      }
      if(m.role==='assistant'&&!m.blocks.some(b=>b.type==='tool_use')){
        if(lastAction?.turn===m.turn_index){
          el(card,'small','回复结束 · 最近动作 '+lastAction.tool+' 验收'+labels[lastAction.status],'check '+lastAction.status)
        }else{
          el(card,'small','回复结束 · 本次指令无动作验收记录')
        }
      }
      if(m.usage)detail(card,'Token 用量',m.usage)
    }
    if(conv?.last_error)el(log,'p',conv.last_error,'error')
  }
  let selectedMode
  function live(s){
    if(s.active_mode){
      selectedMode ??= mode.value
      mode.value=s.active_mode
    }else if(selectedMode){
      mode.value=selectedMode
      selectedMode=null
    }
    const current=cid&&s.active===cid
    $('#phase').textContent=current?s.phase:s.active?'其他对话正在执行':'等待指令'
    $('#draft').textContent=current?s.draft:''
    $('#stop').hidden=!s.active
    $('#stop').textContent=current?'停止执行':'停止运行中的对话'
    $('#send').disabled=sending||!!s.active||!state.configured
    $('#compact').disabled=!cid||!!s.active
    $('#edit').disabled=!cid||!!current
    $('#context').disabled=!cid
    mode.disabled=!!s.active
    pending=current?s.pending:null
    $('#approve').hidden=!pending
    if(pending)$('#approve pre').textContent=pending.name+' '+json(pending.input)
    $('#hint').textContent=!state.configured?'请检查模型接入与 Harness 选项':
      {auto:'将自动执行真实动作',confirm:'每次物理操作前等待批准',readonly:'只允许观察与计算'}[mode.value]
  }
  async function refresh(select){
    const id=++rev
    const status=await api('/status')
    if(id!==rev)return
    if(!state)mode.value=status.default_mode
    state=status
    cid=select||cid||state.active||localStorage.getItem('rua.conversation')
    if(!state.conversations.some(c=>c.id===cid))cid=state.conversations[0]?.id
    const result=cid?await api(path()):null
    if(id!==rev)return
    conv=result?.conversation
    if(cid)localStorage.setItem('rua.conversation',cid)
    $('#list').replaceChildren()
    for(const c of state.conversations){
      const b=el($('#list'),'button',(c.id===state.active?'● ':'')+c.title,c.id===cid?'selected':'')
      el(b,'small',new Date(c.updated_at*1000).toLocaleDateString()+' · '+c.tool_call_count+' 次调用')
      b.onclick=()=>refresh(c.id).catch(error)
    }
    $('#title').textContent=conv?.title||'RUA'
    $('#model').textContent=state.model||'未选择模型'
    $('#stats').textContent=conv?conv.tool_call_count+' 工具 · 输入 '+conv.total_input_tokens+' / 输出 '+conv.total_output_tokens+' · 缓存 '+conv.total_cache_read_tokens:''
    $('.error').textContent=''
    render(result?.messages||[])
    live(state)
    feed.scrollTop=feed.scrollHeight
  }
  const create=async()=> (await api('/conversations','POST',{})).id
  function action(selector,fn){
    $(selector).onclick=async()=>{
      try{await fn()}catch(e){error(e)}
    }
  }
  action('#new',async()=>refresh(await create()))
  action('#send',async()=>{
    const text=$('#message').value.trim()
    if(!text||sending)return
    sending=true
    live(state)
    try{
      if(!cid)cid=await create()
      await api(path()+'/messages','POST',{instruction:text,mode:mode.value})
      $('#message').value=''
      await refresh()
    }finally{sending=false;live(state)}
  })
  $('#message').onkeydown=e=>{
    if(e.key==='Enter'&&!e.shiftKey&&!e.isComposing){e.preventDefault();$('#send').click()}
  }
  mode.onchange=()=>live(state)
  action('#stop',async()=>{if(state.active)await api('/conversations/'+state.active+'/stop','POST')})
  for(const id of ['ok','reject'])action('#'+id,async()=>{
    await api(path()+'/confirm','POST',{approval_id:pending.approval_id,approved:id==='ok',reason:$('#approve input').value})
    $('#approve input').value=''
  })
  action('#compact',async()=>api(path()+'/compact','POST'))
  action('#context',async()=>{
    const c=await api(path()+'/context?mode='+mode.value)
    const box=popup('下次请求预览 · 估计 '+c.estimated_tokens+' / '+c.threshold+' Token 触发压缩')
    el(box,'p',c.model+' · '+c.tools.length+' 个工具 · 图片以尺寸占位')
    for(const [k,title] of Object.entries({stats:'上下文统计',system:'系统提示词',tools:'工具定义',messages:'消息内容'}))
      detail(box,title,c[k])
  })
  action('#edit',async()=>{
    const box=popup('对话设置')
    const input=el(box,'input')
    input.value=conv.title
    el(box,'p','单独覆盖此对话的系统提示词，留空使用 Harness 配置。')
    const prompt=el(box,'textarea')
    prompt.value=conv.system_prompt_override||''
    el(box,'button','保存','primary').onclick=async()=>{
      try{await api(path(),'PATCH',{title:input.value,system_prompt_override:prompt.value})
        dialog.close();await refresh()}catch(e){el(box,'p',e.message,'error')}
    }
    el(box,'button','删除对话').onclick=async()=>{
      if(!confirm('删除对话及所有观测图片？'))return
      try{await api(path(),'DELETE');dialog.close();await refresh()}catch(e){el(box,'p',e.message,'error')}
    }
  })
  await refresh()
  const events=new EventSource('/api/agent/events')
  signal.addEventListener('abort',()=>{events.close();dialog.close()},{once:true})
  events.onmessage=e=>{
    const s=JSON.parse(e.data)
    const reload=s.active!==state.active||s.phase!==state.phase
    Object.assign(state,s)
    live(state)
    if(reload)refresh().catch(error)
    else if(feed.scrollHeight-feed.scrollTop-feed.clientHeight<90)feed.scrollTop=feed.scrollHeight
  }
  events.onerror=()=>error('事件连接中断，正在重连…')
}
