"""Local dual-arm workcell, millimetres. Capsules are simulation proxies."""
from math import dist, radians, degrees
from .arm import fk, HOME, tip, add, sub, ZERO

BASE=(740.,366.,0.)
BALL=(370.,183.,205.,45.)
BLOCK=(231.,183.,437.,26.)
MARGIN=5.
NAMES=('base','upper','forearm','wrist','tool')
RADII=(58.,53.,45.,36.,37.)
SELF=tuple((i,j) for i in range(5) for j in range(i+2,5))


def mirror(p):
    return (BASE[0]-p[0],BASE[1]-p[1],p[2])


def world(q,right=False):
    frames=fk(q)
    if not right:
        return frames
    return [(mirror(p),tuple((-x,-y,z) for x,y,z in r)) for p,r in frames]


def bodies(frames,side):
    path=[frames[i][0] for i in (0,1,3,4,6)]+[tip(frames[-1])]
    return [(side+' '+name,a,b,r) for a,b,r,name in zip(path,path[1:],RADII,NAMES)]


def dot(u,v):
    return u[0]*v[0]+u[1]*v[1]+u[2]*v[2]


def clamp(x):
    return max(0.,min(1.,x))


def at(p,v,s):
    return (p[0]+v[0]*s,p[1]+v[1]*s,p[2]+v[2]*s)


def closest(a,b,c,d):
    # Minimise squared distance on two finite segments, including point and parallel cases.
    u,v,w=sub(b,a),sub(d,c),sub(a,c)
    A,B,C,D,E=dot(u,u),dot(u,v),dot(v,v),dot(u,w),dot(v,w)
    det=A*C-B*B
    s=clamp((B*E-C*D)/det) if det>1e-10*A*C else 0.
    t=clamp((B*s+E)/C) if C else 0.
    s=clamp((B*t-D)/A) if A else 0.
    return at(a,u,s),at(c,v,t)


def nearest(pairs):
    gap=float('inf')
    for (name,a,b,r),(name2,c,d,h) in pairs:
        p,q=closest(a,b,c,d)
        length=dist(p,q)
        if length-r-h<gap:
            gap=length-r-h
            pair=(name,name2)
            witness=at(p,sub(q,p),r/(r+h))
    return dict(gap_mm=round(gap,3),pair=pair,point=witness,blocked=gap<=MARGIN)


def inspect_pose(left,right,ball=BALL):
    L=bodies(world(left),'L')
    R=bodies(world(right,True),'R')
    orb=('sphere',ball[:3],ball[:3],ball[3])
    result={
        'self':nearest((side[i],side[j]) for side in (L,R) for i,j in SELF),
        'dual':nearest((a,b) for a in L for b in R),
        'obstacle':nearest((a,orb) for a in L+R)}
    for name,a,b,r in L[1:]+R[1:]:
        p=min(a,b,key=lambda v:v[2])
        gap=p[2]-r
        if gap<result['obstacle']['gap_mm']:
            result['obstacle']=dict(gap_mm=round(gap,3),pair=(name,'table'),
                                    point=(*p[:2],0),blocked=gap<=MARGIN)
    return result


def status(left,right,ball=BALL):
    report=inspect_pose(left,right,ball)
    return dict(joints_deg=list(map(degrees,left)),right_deg=list(map(degrees,right)),
                clearance=report,obstacle=ball,
                hits=[name for name,item in report.items() if item['blocked']])


def preflight(keys,both,ball):
    for i,q in enumerate(keys):
        right=q if both else HOME
        result=status(q,right,ball)
        if result['hits']:
            return dict(result,state='rejected',reason=result['hits'][0]+'_risk',
                        blocked_at_percent=100*i/(len(keys)-1))
    return None
