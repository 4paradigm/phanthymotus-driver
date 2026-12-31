const titles = {cup:"直立杯",cup_detour:"杯侧有障碍",cup_overhead:"杯顶受阻",cup_blocked:"通道封闭",
  ball:"小球",ball_moved:"小球换位",ball_detour:"球侧有障碍",box:"长方体",
  box_rotated:"长方体旋转",too_wide:"超宽物体",custom:"导入场景"};
const phases = {open:"预张开",transit:"到达预抓位",approach:"接近",close:"闭合",lift:"提起"};
const shapes = {cup:"直立杯",sphere:"小球",box:"长方体"};
const parts = {base:"基座",upper:"上臂",forearm:"前臂",wrist:"腕部",palm:"掌壳",table:"桌面",
  target:"目标",knuckle_L:"左指根",knuckle_R:"右指根",
  finger_L:"左指",finger_R:"右指",pad_L:"左指垫",pad_R:"右指垫"};
const errors = {WIDTH_EXCEEDED:"超出夹爪开度范围",JOINT_LIMIT:"超出关节限位",IK_UNREACHABLE:"逆解未收敛",
  IK_BRANCH_JUMP:"关节解跳变",WRIST_SINGULARITY:"腕部奇异",CLEARANCE:"净空不足",UNVERIFIED:"间隙未证实"};
const fixed=(n,d=1)=>n.toFixed(d).replace(/^-0(\.0+)?$/, "0$1");
const vec=a=>a.map(v=>fixed(v)).join(" / ");
const pair=c=>c.pair.map(id=>parts[id]||"障碍 "+(Number(id.split("_")[1])+1)).join(" ↔ ");
const reason=c=>phases[c.phase]+" · "+(c.pair ? pair(c)+" "+errors[c.reason] : errors[c.reason]);
const seek=byId("seek"), play=byId("play");
let current=0, duration=0, playing=false, previous=0, timer;

function pause() {
  playing=false;
  cancelAnimationFrame(timer);
  play.textContent="▶ 回放";
}

function advance(t) {
  current=Math.min(duration,Math.max(0,t));
  if(duration) {
    const next=Math.max(1,plan.path.findIndex(k=>k.t_s>=current));
    const a=plan.path[next-1], b=plan.path[next];
    const f=(current-a.t_s)/(b.t_s-a.t_s);
    pose={phase:b.phase,joints_rad:mix(a.joints_rad,b.joints_rad,f),
          width_mm:a.width_mm+f*(b.width_mm-a.width_mm)};
    seek.value=current/duration;
    byId("time").textContent=fixed(current)+" / "+fixed(duration)+" s";
    const tool=fk(pose.joints_rad)[6];
    const tcp=add(tool.p,mv(tool.r,report.tcp));
    byId("live").innerHTML="<strong>"+phases[b.phase]+"</strong><span>当前开度 "+fixed(pose.width_mm)+
      " mm</span><span>TCP [ "+vec(tcp)+" ] mm</span>";
  }
  draw();
}

function tick(now) {
  advance(current+(now-previous)*Number(byId("speed").value)/1000);
  previous=now;
  if(current>=duration) pause();
  else timer=requestAnimationFrame(tick);
}

function viewpoint(mode) {
  yaw=.36; pitch=.35; zoom=1.03; focus=[202,0,212];
  if(mode==="top") { yaw=0; pitch=Math.PI/2; focus=[210,40,0]; }
  if(mode==="detail") {
    focus=add(plan.scene.center,[0,0,32]); zoom=2.55;
    pitch=.48; yaw=plan.scene.shape==="cup" ? .62 : .74;
  }
  for(const key of ["iso","top","detail"]) byId(key).classList.toggle("active",mode===key);
  draw();
}

function selectCase(index) {
  pause();
  record=report.cases[index];
  plan=record.plan;
  const ok=plan.selected!==null;
  const {shape,size,center}=plan.scene;
  const valid=plan.ranked.map(i=>plan.candidates[i]);
  choice=ok ? plan.candidates[plan.selected] :
    (plan.candidates.find(c=>c.pair?.includes("target")&&c.phase==="lift")||
      plan.candidates.find(c=>c.joints_rad)||plan.candidates[0]);
  const mode=shape==="cup"?"斜侧抓取":(shape==="sphere"?"俯抓":"短边夹取");
  byId("headline").textContent=shapes[shape]+" · "+(ok?mode:"未找到可行路径");
  byId("caption").textContent=ok?"全程预览 · "+plan.path.length+" 个轨迹点":
    (choice.joints_rad?"受阻姿态示意 · 未执行":"初始姿态 · 未执行");
  byId("state").textContent=ok?"模型检查通过":"拒绝规划";
  byId("state").className=ok?"badge":"badge bad";
  byId("crop").src=record.overlay;
  byId("source").textContent=(record.name==="custom"?"导入":"合成")+" RGB-D 局部图"+
    (ok?" · 紫线为两指接触点连线":" · 目标轮廓");
  byId("notice").hidden=ok;
  byId("notice").textContent=ok?"":"无可回放路径。"+reason(choice)+"。";
  byId("controls").hidden=!ok;
  document.querySelector(".legend").hidden=!ok;
  byId("axes").disabled=!ok;
  const dims=shape==="sphere" ? "Ø "+fixed(size[0]) : shape==="cup" ?
    "Ø "+fixed(size[0])+" × "+fixed(size[2]) : size.map(n=>fixed(n)).join(" × ");
  const metrics=[["拟合尺寸",dims+" mm"],["中心 XYZ",vec(center)]];
  if(ok) {
    const angle=Math.atan2(choice.approach[1],choice.approach[0])*360/tau;
    metrics.push(["预张开 → 接触",fixed(choice.open_mm)+" → "+fixed(choice.contact_mm)+" mm"],
      ["接近方向",shape==="cup" ? "方位 "+fixed(angle,0)+"° · 向下 "+
        fixed(-Math.asin(choice.approach[2])*360/tau,0)+"°" : "竖直向下"],
      ["闭合轴方位",fixed(Math.atan2(choice.closing_axis[1],choice.closing_axis[0])*360/tau,0)+"°"],
      ["提起高度",fixed(plan.lift_mm)+" mm"],
      ["采样最小净空",fixed(choice.closest.gap_mm,2)+" mm"]);
  } else metrics.push(["阻断阶段",phases[choice.phase]],["原因",errors[choice.reason]]);

  byId("stats").innerHTML=metrics.map(([k,v])=>"<dt>"+k+"</dt><dd>"+v+"</dd>").join("");
  const solved=plan.candidates.filter(c=>c.ik_path_found).length;
  byId("tally").textContent="候选 "+plan.candidates.length+"　连续逆解 "+solved+"　全程通过 "+valid.length;
  byId("nearest").hidden=!ok;
  byId("why").textContent=ok ? "选中 #"+(choice.index+1)+"，综合比较净空、关节余量和行程。最小采样间隙位于"+
    phases[choice.closest.phase]+"阶段，"+pair(choice.closest)+"。" :
    reason(choice)+"。本轮没有通过全部约束的方案，未生成运动路径。";
  const ordered=valid.concat(plan.candidates.filter(c=>!c.feasible));
  byId("list").replaceChildren(...ordered.map(c=>{
    const row=document.createElement("div");
    row.textContent="#"+(c.index+1)+"　"+
      (c.feasible ? (c===choice?"选中":"可行")+" · 评分 "+fixed(c.score,2) : reason(c));
    return row;
  }));
  for(const [i,b] of Array.from(byId("cases").children).entries()) b.classList.toggle("active",i===index);
  const link=byId("json");
  if(link.href) URL.revokeObjectURL(link.href);
  link.href=URL.createObjectURL(new Blob([JSON.stringify(plan,null,2)],{type:"application/json"}));
  link.download=record.name+"-plan.json";
  duration=plan.path.at(-1)?.t_s||0;
  pose=choice.joints_rad ? choice : {joints_rad:plan.home_rad,width_mm:0};
  viewpoint("iso");
  advance(plan.path.find(k=>k.phase==="close")?.t_s||0);
}

report.cases.forEach((c,index)=>{
  const b=document.createElement("button");
  b.textContent=titles[c.name];
  b.onclick=()=>selectCase(index);
  byId("cases").append(b);
});
play.onclick=()=>{
  if(playing) {pause();return;}
  if(current>=duration || current===plan.path.find(k=>k.phase==="close").t_s) advance(0);
  playing=true; play.textContent="Ⅱ 暂停"; previous=performance.now();
  timer=requestAnimationFrame(tick);
};
seek.oninput=()=>{pause();advance(+seek.value*duration);};
byId("nearest").onclick=()=>{
  pause();
  advance(choice.closest.t_s);
  viewpoint(["approach","close","lift"].includes(pose.phase) ? "detail" : "iso");
};
byId("snapshot").onclick=e=>{
  const out=document.createElement("canvas");
  out.width=width;out.height=height;
  const g=out.getContext("2d");
  g.fillStyle="#f4f9fb";g.fillRect(0,0,width,height);g.drawImage(canvas,0,0);
  g.scale(Math.min(2,window.devicePixelRatio||1),Math.min(2,window.devicePixelRatio||1));
  g.font="bold 14px sans-serif";g.fillStyle="#193848";
  g.fillText(titles[record.name]+" · "+(duration?phases[pose.phase]+" "+fixed(current)+" s":reason(choice)),15,25);
  g.font="12px sans-serif";
  g.fillText("PiPER · 离线预览 · 未执行",15,canvas.clientHeight-15);
  e.currentTarget.download=record.name+"-view.png";
  e.currentTarget.href=out.toDataURL("image/png");
};
byId("cloud").onclick=()=>{
  byId("cloud").classList.toggle("active");
  draw();
};
byId("axes").classList.add("active");
byId("axes").onclick=()=>{
  markers=!markers;
  byId("axes").classList.toggle("active",markers);
  draw();
};
for(const id of ["iso","top","detail"]) byId(id).onclick=()=>viewpoint(id);
canvas.onpointerdown=e=>canvas.setPointerCapture(e.pointerId);
canvas.onpointermove=e=>{
  if(canvas.hasPointerCapture(e.pointerId)){
    yaw-=e.movementX*.009; pitch=Math.max(.02,Math.min(1.57,pitch+e.movementY*.008));
    draw();
  }
};
canvas.onwheel=e=>{
  e.preventDefault();
  zoom=Math.min(5,Math.max(.42,zoom*Math.exp(-e.deltaY*.001)));
  draw();
};
new ResizeObserver(draw).observe(canvas);
selectCase(0);
