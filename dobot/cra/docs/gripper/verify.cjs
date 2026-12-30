// Node 内置模块。只加载单卡页面的纯模拟逻辑，不需要浏览器、驱动、控制柜或网络。
'use strict';
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const page=fs.readFileSync(path.join(__dirname,'index.html'),'utf8');
const src=page.split('// DOMAIN_START')[1].split('// DOMAIN_END')[0];
const {start,receive,finish,sample,step,inputValue,configIssue,defaultConfig,keys}=vm.runInNewContext(src+'\n;({start,receive,finish,sample,step,inputValue,configIssue,defaultConfig,keys})');
const req={action:'set_position',position:500,confirm_motion:true};
const cfg={...defaultConfig};
let n=0,serial=0;

function test(label,fn){fn();n++;console.log('通过 '+String(n).padStart(2,'0')+'  '+label)}
function make(k='empty',a={},c={},occupied=false){return start({...req,...a},{...cfg,...c},k,'SIM-'+String(++serial).padStart(3,'0'),occupied)}
const writes=t=>t.writes.filter(x=>x.register==='0x0103').length;
function deny(t){assert.equal(t.id,null);assert.equal(t.state,'rejected');assert.equal(t.writes.length,0);assert.equal(t.terminal,0)}
function complete(t){
 for(const p of [.04,.25,.74,1,1.1])step(t,p);
 assert.equal(t.terminal,1);assert.equal(writes(t),1);assert.ok(['completed','failed'].includes(t.state));
 return t;
}
function frame(t,override={}){return receive(t,{id:t.id,fresh:true,alarm:0,code:1,actual:t.request.position,...override})}
console.log('CR3A gripper · 合成数据 · 无外部连接 · 仅原型逻辑');
test('主卡只有 action / position / confirm_motion，页面禁止网络连接',()=>{
 const card=page.split('<article id="card"')[1].split('</article>')[0];
 assert.deepEqual([...card.matchAll(/data-key="([^"]+)"/g)].map(x=>x[1]),['action','position','confirm_motion']);
 assert.ok(!card.includes('#gear'));assert.ok(page.includes("connect-src 'none'"));assert.doesNotMatch(page,/fetch\(|XMLHttpRequest|WebSocket|navigator\.serial/);
});
for(const [key,min,max] of [['position',0,1000],['speed',1,100],['force',20,100]]){
 for(const v of [min,max])test(key+' 合法边界 '+v,()=>{
  assert.equal(inputValue(key,String(v)).value,v);
  const t=complete(key==='position'?make('empty',{position:v}):make('empty',{},{[key]:v}));
  assert.equal(t.state,'completed');assert.ok(t.writes.some(w=>w.value===v));
 });
 test(key+' 范围外、小数、布尔、字符串、非有限数、null 均拦截',()=>{
  for(const v of [min-1,max+1,min+.1,true,false,NaN,Infinity,-Infinity,String(min),'',undefined,null]){
   deny(key==='position'?make('held',{position:v}):make('held',{},{[key]:v}));
  }
 });
 test(key+' 输入层拒绝小数、指数、非法输入态及布尔文本',()=>{
  for(const v of [String(min-1),String(max+1),'7.8','1e2','true','false','NaN'])assert.ok(inputValue(key,v).error);
  assert.ok(inputValue(key,'',true).error);
 });
}
test('位置空白被拦截，0 保留，空白速度与力值省略',()=>{
 assert.ok(inputValue('position','').error);assert.equal(inputValue('position','0').value,0);
 for(const k of ['speed','force'])assert.equal(inputValue(k,'').value,undefined);
 const t=complete(make('empty',{position:0}));assert.equal(t.writes.length,1);assert.equal(t.writes[0].value,0);
});
test('只接受布尔 true，拒绝 1、字符串和漏确认',()=>{
 for(const v of [1,0,'true','TRUE',false,'false',undefined,null])deny(make('empty',{confirm_motion:v}));
});
test('拒绝系统动作入运动路径及主卡塞入额外字段',()=>{
 for(const a of [{action:'info'},{action:'start'},{action:'set'},{speed:50},{force:50}])deny(make('empty',a));
});
test('齿轮共享控制柜连接，速度和夹持力默认留空',()=>{
 assert.deepEqual(cfg,{controller_ip:'192.0.2.1',feedback_port:30004,station:1,baud:115200,format:'8N1'});
 const gear=page.split('<fieldset id="edits">')[1].split('</fieldset>')[0];
 assert.deepEqual([...gear.matchAll(/(?:input|select) class="control" id="([^"]+)"/g)].map(m=>m[1]),[...keys]);
 assert.deepEqual([...gear.matchAll(/id="([^"]+)" data-scope="shared"/g)].map(m=>m[1]),['controller_ip','feedback_port']);
 assert.match(gear,/控制柜 RS-485/);
 assert.doesNotMatch(gear,/设备路径|id="path"|id="transport"/);
});
test('控制柜 IPv4 地址和反馈端口校验，拒绝在主卡覆写共享配置',()=>{
 for(const controller_ip of ['','192.0.2','192.0.2.256','192.00.2.1','localhost','::1','192.0.2.1:29999',null,true,42])deny(make('held',{},{controller_ip}));
 for(const feedback_port of [30004,30005,30006]){
  assert.equal(inputValue('feedback_port',String(feedback_port)).value,feedback_port);
  assert.equal(configIssue({...cfg,controller_ip:'192.0.2.55',feedback_port}),null);
 }
 for(const feedback_port of [29999,30003,30007,30004.5,'30004',null,true])deny(make('held',{},{feedback_port}));
 for(const k of ['controller_ip','feedback_port'])deny(make('held',{[k]:cfg[k]}));
});
test('控制柜 RS-485 站号、波特率和串口格式校验',()=>{
 assert.equal(configIssue({...cfg,station:247}),null);
 for(const baud of [9600,19200,38400,57600,115200])for(const format of ['8N1','8E1','8O1'])assert.equal(configIssue({...cfg,baud,format}),null);
 for(const c of [{station:0},{station:248},{station:true},{station:1.2},{baud:0},{baud:12345},{baud:9600.5},{format:'8Q1'},{unexpected:true}])deny(make('held',{},c));
 const t=complete(make('held',{},{station:17,baud:19200,format:'8E1'}));
 assert.ok(t.events.some(s=>s.includes('控制柜 RS-485 主站 · 站号 17 · 19200 · 8E1')));
 assert.doesNotMatch(JSON.stringify(t),/192\.0\.2\.1/);
});
test('只有确认过的非空设定写入，力→速度→位置，各一次',()=>{
 for(const [c,seq] of [[{},'0x0103'],[{speed:10},'0x0104,0x0103'],[{force:30},'0x0101,0x0103'],[{force:30,speed:10},'0x0101,0x0104,0x0103']]){
  const t=complete(make('empty',{},c));assert.equal(t.writes.map(x=>x.register).join(),seq);
 }
});
test('夹爪任务占用拒绝重入，结束后可再次申请',()=>{
 const t=make();assert.equal(make('empty',{},{},t.state==='running'),null);complete(t);
 const u=make('empty',{},{},t.state==='running');assert.notEqual(u.id,t.id);complete(u);
});
for(const k of ['noDevice','notInit','initing','busy','preAlarm','expired','callback'])test('预检 '+k+' 拒绝且零写入',()=>{
 const t=make(k,{}, {speed:50,force:30});deny(t);assert.equal(t.snapshot.code,null);
});
test('模拟部分失败，速度失败前夹持力生效，位置零写入',()=>{
 const t=make('partial',{}, {speed:50,force:30});
 assert.equal(t.state,'failed');assert.equal(t.terminal,1);assert.equal(writes(t),0);assert.equal(t.writes[0].ack,true);
 assert.equal(t.writes[1].ack,false);assert.match(t.snapshot.message,/已生效夹持力 30%/);
});
test('回执与运动中均无完成事件',()=>{
 const t=make();assert.equal(t.snapshot.code,null);assert.equal(t.terminal,0);step(t,.3);assert.equal(t.snapshot.code,0);assert.equal(t.terminal,0);
});
test('旧帧、其他 ID、未定义状态、无报警字段和位置不符均不能成功',()=>{
 const t=make();
 assert.equal(receive(t,null),false);
 for(const f of [{fresh:false,code:2},{id:'old'},{code:4},{code:true},{alarm:undefined},{actual:640},{actual:-1}])assert.equal(frame(t,f),false);
 assert.equal(t.terminal,0);assert.ok(frame(t));assert.equal(t.terminal,1);
});
for(const [k,status,code] of [['move','completed',1],['empty','completed',1],['held','completed',2],['drop','failed',3],['alarm','failed',null],['offline','failed',null],['stale','failed',null],['timeout','failed',null]]){
 test(k+' 终态唯一，迟到帧不改写，不重发',()=>{
  const t=complete(make(k));assert.equal(t.state,status);assert.equal(t.snapshot.code,code);
  if(code===null)assert.equal(t.snapshot.actual,null);
  if(k==='alarm')assert.equal(t.snapshot.alarm,5);
  if(code===1)assert.equal(t.snapshot.actual,500);
  if(code===2)assert.equal(t.snapshot.actual,640);
  if(code===3)assert.ok(t.events.some(x=>x.includes('观察中')));
  assert.equal(frame(t,{code:2}),false);assert.equal(finish(t,sample('cancel')),false);assert.equal(t.terminal,1);

 });
}
test('报警优先于夹持，原码 35 保留',()=>{
 const t=make();frame(t,{alarm:35,code:2});assert.equal(t.state,'failed');assert.equal(t.snapshot.alarm,35);assert.equal(t.snapshot.code,null);
});
test('掉落时位置不可读也判失败',()=>{
 const t=make();frame(t,{code:3,actual:null});assert.equal(t.state,'failed');assert.equal(t.snapshot.code,3);assert.equal(t.snapshot.actual,null);
});
test('夹持观察阶段掉线，不沿用上一帧已夹住',()=>{
 const t=make('drop');step(t,.7);assert.equal(t.snapshot.code,2);assert.equal(t.terminal,0);
 finish(t,sample('offline',500));assert.equal(t.snapshot.code,null);assert.equal(t.snapshot.actual,null);assert.equal(t.terminal,1);
});
test('中断后不复写终态，不声称物理停止',()=>{
 const t=make('held');step(t,.2);finish(t,sample('cancel',500));step(t,1);
 assert.equal(t.terminal,1);assert.equal(t.reason,'interrupted');assert.match(t.snapshot.message,/不代表物理停爪/);assert.equal(writes(t),1);
});
test('未定义的模拟场景不执行',()=>deny(make('unknown')));
console.log('合计 '+n+' 项通过。零硬件调用。未覆盖实际驱动、通信、并发调度和 ACP。');
