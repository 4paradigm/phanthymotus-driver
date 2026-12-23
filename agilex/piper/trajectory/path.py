from bisect import bisect_left
from math import dist, sin, tau

FIELDS = {'width_mm': (80,10,140), 'height_mm': (120,10,200), 'duration_s': (10,3,30)}


def plan(width_mm=80, height_mm=120, duration_s=10):
    for key, value in locals().copy().items():
        _, low, high = FIELDS[key]
        if type(value) is not int or not low <= value <= high:
            raise ValueError(key)
    curve = []
    lengths = [0.]
    for i in range(4097):
        a = tau*i/4096
        p = (width_mm*sin(2*a)/2, 0., height_mm*sin(a)/2)
        if i in (0,2048,4096):
            p = (0.,0.,0.)
        if curve:
            lengths.append(lengths[-1]+dist(p,curve[-1]))
        curve.append(p)
    n = duration_s*1000
    points = []
    for i in range(n+1):
        u = i/n
        s = lengths[-1]*u**3*(10-15*u+6*u*u)
        j = max(1, min(4096, bisect_left(lengths,s)))
        f = (s-lengths[j-1])/(lengths[j]-lengths[j-1])
        points.append(tuple(a+f*(b-a) for a,b in zip(curve[j-1],curve[j])))
    points[0] = points[n//2] = points[-1] = curve[0]
    return points
