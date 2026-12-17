"""Fail-closed region geometry, independent of ROS; distances in metres."""
import math

def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
def distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1];d=dx*dx+dy*dy
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d)) if d else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
def intersects(a,b,c,d):
    if any(distance(p,u,v)<1e-9 for p,u,v in ((a,c,d),(b,c,d),(c,a,b),(d,a,b))):return True
    return cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0
def edges(p):return list(zip(p,p[1:]+p[:1]))
def polygon(region):
    if not region.get('confirmed') or region.get('frame')!='odom':raise ValueError('region_not_confirmed')
    p=region.get('allowed_polygon')
    if p is None:
        x0,x1,y0,y1=[region[k] for k in ('xmin','xmax','ymin','ymax')]
        if not all(math.isfinite(v) for v in (x0,x1,y0,y1)) or not(x0<x1 and y0<y1):raise ValueError('invalid_region')
        p=[[x0,y0],[x1,y0],[x1,y1],[x0,y1]]
    if not isinstance(p,list) or len(p)<3:raise ValueError('invalid_region_polygon')
    if any(not isinstance(v,(list,tuple)) or len(v)!=2 or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in v) for v in p):raise ValueError('invalid_region_polygon')
    if any(math.dist(a,b)<1e-8 for a,b in edges(p)):raise ValueError('invalid_region_polygon')
    if abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in edges(p)))<1e-8:raise ValueError('invalid_region_polygon')
    ee=edges(p)
    for i,(a,b) in enumerate(ee):
        for j,(c,d) in enumerate(ee):
            if j<=i or j==i+1 or (i==0 and j==len(ee)-1):continue
            if intersects(a,b,c,d):raise ValueError('invalid_region_polygon')
    radius=region.get('robot_radius',.32)
    if not isinstance(radius,(int,float)) or not math.isfinite(radius) or radius<=0:raise ValueError('invalid_region_radius')
    return p
def contains(p,point):
    x,y=point;inside=False
    for a,b in edges(p):
        if distance(point,a,b)<1e-10:return True
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:inside=not inside
    return inside
def segment_safe(region,a,b,radius=None):
    p=polygon(region);r=region.get('robot_radius',.32) if radius is None else radius
    if not all(math.isfinite(v) for v in (*a,*b,r)) or r<=0:return False
    if not contains(p,a) or not contains(p,b):return False
    for c,d in edges(p):
        if intersects(a,b,c,d):return False
        if min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))<r-1e-9:return False
    return True
def motion_safe(region,x,y,yaw,v,w):
    # Constant-twist trajectory for 0.5 s. Inflation covers the arc between samples.
    if not all(math.isfinite(z) for z in (x,y,yaw,v,w)):return False
    r=region.get('robot_radius',.32)+.005
    previous=(x,y)
    for i in range(11):
        t=i*.05
        point=(x+v*t*math.cos(yaw),y+v*t*math.sin(yaw)) if abs(w)<1e-9 else (x+v/w*(math.sin(yaw+w*t)-math.sin(yaw)),y-v/w*(math.cos(yaw+w*t)-math.cos(yaw)))
        if not segment_safe(region,previous,point,r):return False
        previous=point
    return True
