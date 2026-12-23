"""PiPER fixed-orientation kinematics. mm, rad; rotation matrices stored by columns."""
from math import sin, cos, radians, degrees, dist
from pathlib import Path
import xml.etree.ElementTree as ET

I = ((1,0,0),(0,1,0),(0,0,1))
ZERO = (0,0,0)
ROOT = Path(__file__).parent
MODEL = ET.parse(ROOT.parent/'resource/upstream/piper_description.urdf').getroot()


def add(a,b):
    return (a[0]+b[0],a[1]+b[1],a[2]+b[2])


def sub(a,b):
    return (a[0]-b[0],a[1]-b[1],a[2]-b[2])


def cross(a,b):
    x,y,z=a
    i,j,k=b
    return (y*k-z*j,z*i-x*k,x*j-y*i)


def rot(r,p):
    a,b,c=r
    x,y,z=p
    return (x*a[0]+y*b[0]+z*c[0],x*a[1]+y*b[1]+z*c[1],x*a[2]+y*b[2]+z*c[2])


def mul(a,b):
    return (rot(a,b[0]),rot(a,b[1]),rot(a,b[2]))


def rz(t):
    c,s=cos(t),sin(t)
    return ((c,s,0),(-s,c,0),(0,0,1))


def origin(j):
    o=j.find('origin')
    x,y,z=map(float,o.get('rpy').split())
    rx=((1,0,0),(0,cos(x),sin(x)),(0,-sin(x),cos(x)))
    ry=((cos(y),0,-sin(y)),(0,1,0),(sin(y),0,cos(y)))
    return tuple(1000*float(v) for v in o.get('xyz').split()),mul(rz(z),mul(ry,rx))


JOINTS=[MODEL.find(f"joint[@name='joint{i}']") for i in range(1,7)]
if any(j.find('axis').get('xyz')!='0 0 1' for j in JOINTS):
    raise ValueError('Unexpected URDF axis')
ORIGINS=list(map(origin,JOINTS))
LIMITS=[tuple(float(j.find('limit').get(k)) for k in ('lower','upper','velocity')) for j in JOINTS]
HOME=tuple(map(radians,(28,55,-65,18,50,-12)))
TIP=(0,0,135.8)  # virtual midpoint of the two finger origins


def fk(q):
    p,r=ZERO,I
    frames=[(p,r)]
    for (t,m),a in zip(ORIGINS,q):
        p=add(p,rot(r,t))
        r=mul(mul(r,m),rz(a))
        frames.append((p,r))
    return frames


def tip(frame):
    p,r=frame
    return add(p,rot(r,TIP))


CENTER=tip(fk(HOME)[-1])
ATTITUDE=fk(HOME)[-1][1]


def solve(rows):
    for i in range(6):
        k=max(range(i,6),key=lambda j:abs(rows[j][i]))
        rows[i],rows[k]=rows[k],rows[i]
        pivot=rows[i][i]
        if abs(pivot)<1e-8:
            raise ValueError('singular pose')
        row=[v/pivot for v in rows[i]]
        rows[i]=row
        for j in range(6):
            if j!=i:
                f=rows[j][i]
                rows[j]=[a-f*b for a,b in zip(rows[j],row)]
    return [r[-1] for r in rows]


def inverse(offset,q):
    goal=add(CENTER,offset)
    for _ in range(8):
        frames=fk(q)
        pos=tip(frames[-1])
        dp=sub(goal,pos)
        dr=[cross(a,b) for a,b in zip(frames[-1][1],ATTITUDE)]
        error=dp+tuple(sum(x)/2 for x in zip(*dr))
        if dist(dp,ZERO)<.005 and max(map(abs,error[3:]))<.00001:
            return q
        cols=[cross(r[2],sub(pos,p))+r[2] for p,r in frames[1:]]
        dq=solve([list(row) for row in zip(*cols,error)])
        q=tuple(a+b for a,b in zip(q,dq))
        if any(not lo<=a<=hi for a,(lo,hi,_) in zip(q,LIMITS)):
            raise ValueError('joint limit')
    raise ValueError('IK did not converge')


SEGMENTS=250


def trajectory(points):
    q=HOME
    keys=[q]
    for offset in points[::(len(points)-1)//SEGMENTS][1:]:
        q=inverse(offset,q)
        keys.append(q)
    keys[-1]=HOME
    dt=(len(points)-1)/(1000*SEGMENTS)
    for a,b in zip(keys,keys[1:]):
        if any(abs(x-y)>dt*v for x,y,(_,_,v) in zip(a,b,LIMITS)):
            raise ValueError('joint speed limit')
    return keys


def sample(keys,i,n):
    j=min(SEGMENTS-1,i*SEGMENTS//n)
    t=i*SEGMENTS/n-j
    q=tuple(a+(b-a)*t for a,b in zip(keys[j],keys[j+1]))
    p=sub(tip(fk(q)[-1]),CENTER)
    return dict(joints_deg=[round(degrees(v),5) for v in q],fk_xyz_mm=[round(v,4) for v in p])
