"""Orthographic 3D software renderer for the six revolute URDF frames."""
import json
import ctypes as ct
from functools import lru_cache
from io import BytesIO
from math import radians, degrees, hypot
from PIL import Image, ImageDraw, ImageFont
from agilex.piper.trajectory.arm import HOME, CENTER, LIMITS, add, sub, rot, cross, fk, tip
from agilex.piper.trajectory import collision as col

from pathlib import Path
ROOT=Path(__file__).parent
MESH=json.loads((ROOT/'display.json').read_text())
WHITE,GRAY,TEAL,AMBER='#eff5ff','#98aec9','#45e7c0','#ffba4a'


@lru_cache(None)
def font(size):
    try:
        return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',size,
                                  layout_engine=ImageFont.Layout.BASIC)
    except OSError:
        return ImageFont.truetype('arial.ttf',size)


def project(p):
    x,y,z=p
    x,y=x-370,y-183
    depth=.10*x-.995*y
    return 320+.53*(.995*x+.10*y),445-.53*(.94*z-.34*depth),.94*depth+.34*z


@lru_cache(None)
def native():
    lib=ct.CDLL(str(ROOT/'dual.so'))
    lib.draw.argtypes=[ct.c_void_p]*4+[ct.c_int]*2
    lib.draw.restype=None
    vertices,faces=[],[]
    for part,(idx,vs,fs) in enumerate(MESH+MESH):
        offset=len(vertices)//4
        for v in vs:
            vertices.extend([idx+7*(part//10),*v])
        for a,b,c in fs:
            faces.extend([offset+a,offset+b,offset+c,int(part%10 in (2,3,5,8,9))+2*(part//10)])
    return lib,(ct.c_double*len(vertices))(*vertices),(ct.c_int*len(faces))(*faces)


def draw_robot(img,d,frames):
    if (ROOT/'dual.so').exists():
        lib,vs,fs=native()
        pose=[]
        for p,r in frames:
            pose.extend(project(p))
            for axis in r:
                pose.extend(sub(project(axis),project((0,0,0))))
        pixels=ct.create_string_buffer(img.crop((0,0,640,548)).tobytes())
        lib.draw(pixels,(ct.c_double*168)(*pose),vs,fs,len(vs)//4,len(fs)//4)
        img.paste(Image.frombytes('RGB',(640,548),pixels.raw),(0,0))
        return
    triangles=[]
    for part,(idx,vs,faces) in enumerate(MESH+MESH):
        p,r=frames[idx+7*(part//10)]
        coords=[project(add(p,rot(r,v))) for v in vs]
        color=((162,195,234) if part<10 else (238,176,114)) if part%10 in (2,3,5,8,9) else (79,112,151)
        for i,j,k in faces:
            a,b,c=coords[i],coords[j],coords[k]
            x,y,z=cross(sub(b,a),sub(c,a))
            if z>=0:
                continue
            light=.56+.55*max(0,(x*.32+y*.66-z*.68)/hypot(x,y,z))
            shade=tuple(min(255,int(t*light)) for t in color)
            triangles.append((a[2]+b[2]+c[2],(a[:2],b[:2],c[:2]),shade))
    triangles.sort(key=lambda t:t[0])
    for _,face,col in triangles:
        d.polygon(face,fill=col)


@lru_cache(256)
def glyph(char,size,c):
    tile=Image.new('RGBA',(size*2,size*2))
    f=font(size)
    ImageDraw.Draw(tile).text((0,0),char,font=f,fill=c)
    return tile,round(f.getlength(char))


def render(s):
    img=Image.new('RGB',(960,600),'#0c1728')
    d=ImageDraw.Draw(img)
    def text(x,y,t,size=16,c=GRAY):
        for char in t:
            tile,advance=glyph(char,size,c)
            img.paste(tile,(int(x),int(y)),tile)
            x+=advance
    def dot(p,r,c):
        x,y=p[:2]
        d.ellipse((x-r,y-r,x+r,y+r),fill=c)
    state=s['state']
    total=s.get('duration_ms',0)
    ms=s.get('elapsed_ms',0)
    progress=ms/max(total,1)
    angles=s.get('joints_deg',list(map(degrees,HOME)))
    right=s.get('right_deg',list(map(degrees,HOME)))
    left_frames=col.world(tuple(map(radians,angles)))
    right_frames=col.world(tuple(map(radians,right)),True)
    risk=s.get('blocked_pose',s)
    hits=risk.get('hits',[])
    report=risk.get('clearance',{})
    red='#ff626e'
    for v in range(-200,1001,100):
        d.line([project((v,y,0))[:2] for y in (-200,600)],fill='#223953')
    for v in range(-200,601,100):
        d.line([project((x,v,0))[:2] for x in (-200,1000)],fill='#223953')
    ball=s.get('obstacle',col.BALL)
    bx,by,_=project(ball[:3])
    rr=ball[3]*.53
    dot((bx,by),rr,red if 'obstacle' in hits else '#a379df')
    dot((bx-.25*rr,by-.25*rr),.52*rr,'#d0b4fa')
    draw_robot(img,d,left_frames+right_frames)
    d.rectangle((640,0,960,600),fill='#122238')
    text(22,15,'PiPER   /   DUAL IK',21,WHITE)
    text(484,18,'LOCAL SIM',16,TEAL)
    text(22,63,'L   '+('DRAW' if state=='running' else 'LEFT'),15,'#aaceff')
    text(497,63,'R   '+('DRAW' if s.get('both') and state=='running' else 'RIGHT'),15,AMBER)
    text(660,15,'RISK PREVIEW' if s.get('diagnostic') else state.upper(),21,red if hits else TEAL)
    text(660,59,'Clearance   /   mm',16,WHITE)
    for j,(kind,title) in enumerate([('self','Self'),('dual','Arm to arm'),('obstacle','Environment')]):
        row=report.get(kind)
        color=red if kind in hits else TEAL
        y=96+j*63
        text(662,y,title,17,color)
        if row:
            text(849,y,format(row['gap_mm'],'.1f'),17,color)
            text(662,y+23,'  /  '.join(row['pair']),14,GRAY)
    text(662,291,'Guard  5 mm     /     proxies',15)
    text(662,331,'Axis       Left          Right',16,WHITE)
    for i,(a,b) in enumerate(zip(angles,right)):
        y=366+i*34
        text(662,y,'J'+str(i+1))
        text(725,y,f'{a:+.1f}°',16,'#aaceff')
        text(838,y,f'{b:+.1f}°',16,AMBER)
    if s.get('path'):
        for right_side,frames in [(False,left_frames),(True,right_frames)]:
            if right_side and not s.get('both'):
                continue
            def coord(u,v):
                p=add(CENTER,(u,0,v))
                return project(col.mirror(p) if right_side else p)[:2]
            d.line([coord(*p) for p in s['path']],fill=GRAY,width=2)
            end=project(tip(frames[-1]))[:2]
            if 'elapsed_ms' in s:
                i=int((len(s['trace'])-1)*progress)
                d.line([coord(*p) for p in s['trace'][:i+1]]+[end],fill=TEAL,width=3)
            dot(end,5,AMBER)
    for key in hits:
        row=report[key]
        x,y,_=project(row['point'])
        d.ellipse((x-24,y-24,x+24,y+24),outline=red,width=4)
        dot((x,y),6,red)
        for side,frames in [('L',left_frames),('R',right_frames)]:
            for name,p,q,_ in col.bodies(frames,side):
                if name in row['pair']:
                    d.line([project(p)[:2],project(q)[:2]],fill=red,width=4)
    d.rectangle((0,548,639,599),fill='#0c1728')
    if hits:
        pair='  /  '.join(report[hits[0]]['pair'])
        text(20,561,'BLOCKED     '+pair,18,red)
    elif state=='rejected':
        text(20,561,s['reason'],16,red)
    else:
        text(20,560,f'{ms/1000:.2f} / {total/1000:g} s',18,WHITE)
        d.line((182,573,610,573),fill='#344964',width=5)
        d.line((182,573,182+428*progress,573),fill=TEAL,width=5)
    buf=BytesIO()
    img.save(buf,'JPEG',quality=87)
    return buf.getvalue()
