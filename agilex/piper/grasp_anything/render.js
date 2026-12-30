// Orthographic replay of the URDF chain. No WebGL, CDN, or local server.
const byId = id => document.getElementById(id);
const canvas = byId("canvas"), ctx = canvas.getContext("2d");
const add = (a,b) => a.map((x,i) => x+b[i]);
const sub = (a,b) => a.map((x,i) => x-b[i]);
const mul = (a,s) => a.map(x => s*x);
const dot = (a,b) => a.reduce((s,x,i) => s+x*b[i],0);
const cross = ([x,y,z],[u,v,w]) => [y*w-z*v,z*u-x*w,x*v-y*u];
const unit = a => mul(a,1/(Math.hypot(...a)||1));
const mix = (a,b,t) => add(a,mul(sub(b,a),t));
const mv = (r,x) => r.map(row => dot(row,x));
const transpose = a => a[0].map((_,j) => a.map(row => row[j]));
const mm = (a,b) => a.map(row => mv(transpose(b),row));
const rz = a => [[Math.cos(a),-Math.sin(a),0],[Math.sin(a),Math.cos(a),0],[0,0,1]];
const tau = Math.PI*2;
const colors = {transit:"#3880e5",approach:"#00877a",lift:"#df741f",close:"#974eca"};
let yaw, pitch, focus, zoom, markers=true, plan, choice, pose, record;
let origin, right, up, front, scale, width, height;
let pixels, depth, layer = document.createElement("canvas"), raster=layer.getContext("2d");

function fk(joints) {
  let p=[0,0,0], r=rz(0), frames=[{p,r}];
  report.origins.forEach(([offset,mount],i) => {
    p=add(p,mv(r,offset));
    r=mm(mm(r,mount),rz(joints[i]));
    frames.push({p,r});
  });
  return frames;
}

function project(p) {
  const d=sub(p,focus);
  return [origin[0]+scale*dot(d,right),origin[1]-scale*dot(d,up),dot(d,front)];
}

function stroke(p,q,color,size=1) {
  ctx.beginPath();
  ctx.moveTo(p[0],p[1]); ctx.lineTo(q[0],q[1]);
  ctx.lineWidth=size; ctx.strokeStyle=color; ctx.stroke();
}

// A depth buffer keeps fingers, payload and thin obstacles in the right order.
function triangle(a,b,c,color) {
  const x0=Math.max(0,Math.floor(Math.min(a[0],b[0],c[0])));
  const x1=Math.min(width-1,Math.ceil(Math.max(a[0],b[0],c[0])));
  const y0=Math.max(0,Math.floor(Math.min(a[1],b[1],c[1])));
  const y1=Math.min(height-1,Math.ceil(Math.max(a[1],b[1],c[1])));
  if(x1<x0 || y1<y0) return;
  const u=sub(b,a),v=sub(c,a);
  const det=u[0]*v[1]-v[0]*u[1];
  if(Math.abs(det)<.001) return;
  const n=unit(cross([u[0]/scale,-u[1]/scale,u[2]],[v[0]/scale,-v[1]/scale,v[2]]));
  const light=.7+.4*dot(n,[-.42,.75,.5])*Math.sign(n[2]);
  const red=color[0]*light,green=color[1]*light,blue=color[2]*light;
  for(let y=y0;y<=y1;y++) {
    for(let x=x0;x<=x1;x++) {
      const j=((x-a[0])*v[1]-(y-a[1])*v[0])/det;
      const k=((y-a[1])*u[0]-(x-a[0])*u[1])/det;
      if(j<0 || k<0 || j+k>1) continue;
      const index=y*width+x, z=a[2]+j*u[2]+k*v[2];
      if(depth[index]>=z) continue;
      depth[index]=z;
      const i=index*4;
      pixels.data[i]=red; pixels.data[i+1]=green; pixels.data[i+2]=blue; pixels.data[i+3]=255;
    }
  }
}

function cuboid(center,size,r,color) {
  const pts=Array.from({length:8},(_,i) => project(add(center,mv(r,
    size.map((x,j) => x*((i>>j & 1)-.5))))));
  for(const [a,b,c,d] of [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]) {
    triangle(pts[a],pts[b],pts[c],color);
    triangle(pts[c],pts[d],pts[a],color);
  }
}

function drawTarget(center,r,scene) {
  const [w,,h]=scene.size, orange=[250,153,56];
  if(scene.shape==="box") {
    cuboid(center,scene.size,mm(r,rz(scene.yaw)),orange);
    return;
  }
  const sphere=scene.shape==="sphere";
  const rings=sphere ? Array.from({length:25},(_,i) =>
    [w/2*Math.sin(i*tau/48),-w/2*Math.cos(i*tau/48)]) :
    [[0,-h/2],[w/2,-h/2],[w/2,h/2],[w/2-4,h/2],[w/2-4,-h/2+6],[0,-h/2+6]];
  let last;
  rings.forEach(([radius,z],j) => {
    const pts=Array.from({length:49},(_,i) => project(add(center,mv(r,
      [radius*Math.cos(i*tau/48),radius*Math.sin(i*tau/48),z]))));
    const color=sphere||j<3 ? orange : (j===3 ? [255,214,138] : [174,88,36]);
    if(last) for(let i=0;i<48;i++) {
      triangle(last[i],last[i+1],pts[i],color);
      triangle(pts[i],pts[i+1],last[i+1],color);
    }
    last=pts;
  });
}

function drawArm(frames) {
  report.mesh.forEach(([idx,vs,faces],part) => {
    const {p,r}=frames[idx];
    // Simplified finger meshes were exported at +/-16 mm.
    const dy=part>=8 ? (part===8?-1:1)*(pose.width_mm/2-16) : 0;
    const point=add(p,mv(r,[0,dy,0]));
    const vertices=vs.map(v => project(add(point,mv(r,v))));
    const color=part===2||part===3||part===5 ? [165,195,218] :
                part>=8 ? [91,122,146] : [59,81,103];
    for(const [i,j,k] of faces) triangle(vertices[i],vertices[j],vertices[k],color);
  });
}

function label(p,text,color,dx,dy) {
  const x=p[0]+dx, y=p[1]+dy;
  ctx.font='bold 12px "Segoe UI","Microsoft YaHei",sans-serif';
  const w=ctx.measureText(text).width;
  ctx.beginPath(); ctx.arc(p[0],p[1],4,0,tau);
  ctx.fillStyle=color; ctx.fill(); ctx.strokeStyle="#fff"; ctx.lineWidth=1.5; ctx.stroke();
  ctx.fillStyle="#ffffffee";
  ctx.beginPath();ctx.roundRect(x-w/2-6,y-11,w+12,22,5);ctx.fill();
  ctx.fillStyle=color; ctx.textAlign="center"; ctx.textBaseline="middle"; ctx.fillText(text,x,y);
}

function arrow(a,b,color) {
  const p=project(a),q=project(b);
  const angle=Math.atan2(q[1]-p[1],q[0]-p[0]);
  stroke(p,q,color,2.5);
  for(const side of [-1,1]) {
    const theta=angle+side*.5;
    stroke(q,[q[0]-10*Math.cos(theta),q[1]-10*Math.sin(theta)],color,2.5);
  }
}

function draw() {
  const dpr=Math.min(2,window.devicePixelRatio||1);
  const w=Math.round(canvas.clientWidth*dpr), h=Math.round(canvas.clientHeight*dpr);
  if(!plan || !w || !h) return;
  if(width!==w || height!==h) {
    width=layer.width=canvas.width=w;
    height=layer.height=canvas.height=h;
    pixels=raster.createImageData(w,h);
    depth=new Float32Array(w*h);
  }
  const s=plan.scene, z=s.table_z;
  front=[Math.sin(yaw)*Math.cos(pitch),-Math.cos(yaw)*Math.cos(pitch),Math.sin(pitch)];
  right=[Math.cos(yaw),Math.sin(yaw),0];
  up=cross(front,right);
  scale=Math.min(width/780,height/650)*zoom;
  origin=[width/2,height*.51];
  ctx.clearRect(0,0,width,height);
  for(let i=-1000;i<=1000;i+=50) {
    const grid = i%200===0 ? "#cad9e3" : "#e0eaef";
    stroke(project([i,-1000,z]),project([i,1000,z]),grid,dpr);
    stroke(project([-1000,i,z]),project([1000,i,z]),grid,dpr);
  }
  const frames=fk(pose.joints_rad), tool=frames[6];
  let obj=s.center, rot=rz(0);
  if(pose.phase==="lift") {
    const start=plan.path.find(item => item.phase==="close");
    const before=start ? fk(start.joints_rad)[6] : {
      r:transpose([cross(choice.closing_axis,choice.approach),choice.closing_axis,choice.approach])
    };
    rot=mm(tool.r,transpose(before.r));
    obj=add(add(tool.p,mv(tool.r,report.tcp)),mv(rot,sub(s.center,start?.tcp_mm||choice.tcp_mm)));
  }
  for(const [point,radius] of [[obj,s.size[0]*.7],[frames[0].p,76]]) {
    const [x,y]=project([point[0],point[1],z]);
    ctx.save();ctx.translate(x,y);ctx.scale(radius*scale,radius*scale*Math.max(.15,Math.sin(pitch)));
    const shadow=ctx.createRadialGradient(0,0,0,0,0,1.35);
    shadow.addColorStop(0,"#11263666");shadow.addColorStop(1,"#24384a00");
    ctx.fillStyle=shadow;ctx.fillRect(-2,-2,4,4);ctx.restore();
  }

  pixels.data.fill(0); depth.fill(-Infinity);
  if(byId("cloud").classList.contains("active")) {
    // Show only the measured surface. The rigid fit carries these points on lift.
    const radius=Math.max(1,Math.round(1.1*scale));
    for(const pt of record.points) {
      const [x,y,d]=project(add(obj,mv(rot,sub(pt,s.center))));
      const shade=Math.min(1,Math.max(0,(pt[2]-s.table_z)/s.size[2]));
      for(let i=Math.round(y)-radius;i<=Math.round(y)+radius;i++) {
        for(let j=Math.round(x)-radius;j<=Math.round(x)+radius;j++) {
          const off=i*width+j;
          if(i<0||i>=height||j<0||j>=width||d<depth[off]) continue;
          depth[off]=d;
          pixels.data.set([180+70*shade,54+105*shade,30,255],off*4);
        }
      }
    }
  } else drawTarget(obj,rot,s);
  for(const b of s.obstacles) {
    const lo=b.slice(0,3),hi=b.slice(3);
    cuboid(mix(lo,hi,.5),sub(hi,lo),rz(0),[221,95,84]);
  }
  drawArm(frames);
  raster.putImageData(pixels,0,0);
  ctx.drawImage(layer,0,0);

  // Trace is deliberately drawn above the robot, even when hidden by a link.
  ctx.save(); ctx.scale(dpr,dpr);
  const pos=p => mul(project(p),1/dpr);
  ctx.lineCap="round";
  for(let i=1;i<plan.path.length;i++) {
    const a=plan.path[i-1],b=plan.path[i];
    if(b.phase==="open"||b.phase==="close") continue;
    ctx.globalAlpha=.94;
    stroke(pos(a.tcp_mm),pos(b.tcp_mm),colors[b.phase],3.5);
  }
  ctx.globalAlpha=1;
  if(plan.path.length && markers) {
    label(pos(plan.path[0].tcp_mm),"起点",colors.transit,-15,-20);
    const end=pos(plan.path.at(-1).tcp_mm);
    label(end,"提起",colors.lift,31,-10);
    label(pos(choice.pregrasp_mm),"预抓",colors.approach,-29,-12);
    label(pos(choice.tcp_mm),"抓取",colors.close,32,17);
    ctx.save();ctx.scale(1/dpr,1/dpr);
    arrow(choice.pregrasp_mm,choice.tcp_mm,colors.approach);
    for(const sign of [-1,1]) {
      const v=mul(choice.closing_axis,sign);
      arrow(add(choice.tcp_mm,mul(v,choice.contact_mm/2+38)),
            add(choice.tcp_mm,mul(v,choice.contact_mm/2)),colors.close);
    }
    ctx.restore();
  }
  if(!plan.path.length && choice.at_mm) {
    label(pos(choice.at_mm),"受阻姿态 · TCP","#ad3932",-35,26);
    const blocker=choice.pair?.find(id=>id.startsWith("obstacle_"));
    if(blocker) {
      const bounds=s.obstacles[Number(blocker.split("_")[1])];
      const center=mix(bounds.slice(0,3),bounds.slice(3),.5);
      label(pos(center),"障碍物","#ad3932",42,-16);
    }
  }
  const here=pos(add(tool.p,mv(tool.r,report.tcp)));
  ctx.beginPath();ctx.arc(here[0],here[1],6,0,tau);
  ctx.strokeStyle="#1c384a";ctx.lineWidth=1.7;ctx.stroke();
  if(choice.closest && current===choice.closest.t_s) {
    label(here,"最小间隙时的 TCP","#ad3932",-86,40);
  }
  const corner=[45,height/dpr-88];
  for(const [i,color] of ["#c45551","#008777","#3576cb"].entries()) {
    const end=[corner[0]+right[i]*26,corner[1]-up[i]*26];
    stroke(corner,end,color,2);
    ctx.fillStyle=color;ctx.font="bold 11px Arial";ctx.fillText("XYZ"[i],end[0]+3,end[1]-3);
  }
  ctx.restore();
}
