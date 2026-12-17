"""Map-space sampling; occupied and unknown cells are never traversed."""
import math
from collections import deque
import cv2
import numpy as np

def yaw(q):
 return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def grid_to_world(m, x, y):
 a=yaw(m.info.origin.orientation);r=m.info.resolution
 xx=(x+.5)*r;yy=(y+.5)*r;p=m.info.origin.position
 return p.x+math.cos(a)*xx-math.sin(a)*yy,p.y+math.sin(a)*xx+math.cos(a)*yy

def world_to_grid(m, x, y):
 a=yaw(m.info.origin.orientation);p=m.info.origin.position;r=m.info.resolution
 dx=x-p.x;dy=y-p.y
 return int(math.floor((math.cos(a)*dx+math.sin(a)*dy)/r)),int(math.floor((-math.sin(a)*dx+math.cos(a)*dy)/r))

def reachable(m, position, radius=.30):
 g=np.array(m.data,dtype=np.int16).reshape(m.info.height,m.info.width)
 # Full robot footprint must be in observed free space.
 clear=cv2.distanceTransform((g==0).astype(np.uint8),cv2.DIST_L2,5)*m.info.resolution
 free=(g==0)&(clear>=radius)
 sx,sy=world_to_grid(m,*position[:2]);h,w=g.shape
 dist=np.full((h,w),np.inf,dtype=np.float32)
 if not(0<=sx<w and 0<=sy<h) or g[sy,sx]!=0:return g,free,dist
 # Permit departure from a partly unobserved start only through known free cells.
 free[sy,sx]=True;dist[sy,sx]=0;queue=deque([(sx,sy)])
 while queue:
  x,y=queue.popleft()
  for nx,ny in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
   if 0<=nx<w and 0<=ny<h and free[ny,nx] and not np.isfinite(dist[ny,nx]):
    dist[ny,nx]=dist[y,x]+m.info.resolution;queue.append((nx,ny))
 return g,free,dist

def frontier_candidates(m, position, visited, max_count=12):
 g,free,dist=reachable(m,position)
 unknown=(g<0).astype(np.uint8)
 # Stand off from unknown by the footprint radius, looking toward its boundary.
 near=cv2.dilate(unknown,np.ones((19,19),np.uint8)).astype(bool)
 ys,xs=np.where(free & np.isfinite(dist)&near&(dist>.25))
 ranked=[]
 for y,x in zip(ys[::3],xs[::3]):
  wx,wy=grid_to_world(m,int(x),int(y))
  if any(math.hypot(wx-v[0],wy-v[1])<.4 for v in visited):continue
  win=unknown[max(0,y-14):y+15,max(0,x-14):x+15]
  gain=int(win.sum())
  if gain<3:continue
  uy,ux=np.where(win)
  tx=(ux.mean()+max(0,x-14)-x);ty=(uy.mean()+max(0,y-14)-y)
  angle=math.atan2(ty,tx)+yaw(m.info.origin.orientation)
  ranked.append((dist[y,x]-.003*gain,wx,wy,angle))
 ranked.sort()
 chosen=[]
 for _,x,y,a in ranked:
  if all(math.hypot(x-p[0],y-p[1])>.5 for p in chosen):chosen.append((x,y,a))
  if len(chosen)>=max_count:break
 return chosen

def observation_candidates(m, position, step=.5):
 g,free,dist=reachable(m,position)
 stride=max(1,round(step/m.info.resolution))
 result=[]
 for y in range(0,m.info.height,stride):
  for x in range(0,m.info.width,stride):
   if free[y,x] and np.isfinite(dist[y,x]):
    wx,wy=grid_to_world(m,x,y)
    # Eight headings include translated views around occluders.
    for angle in np.arange(0,2*math.pi,math.pi/4):
     result.append((wx,wy,float(angle)))
 return result

def view_score(m, view, seen):
 x,y,a=view
 h,w=m.info.height,m.info.width
 g=np.array(m.data,dtype=np.int16).reshape(h,w)
 cells=set()
 for angle in np.linspace(a-.5,a+.5,19):
  for d in np.arange(.4,2.0,.1):
   gx,gy=world_to_grid(m,x+d*math.cos(angle),y+d*math.sin(angle))
   if not(0<=gx<w and 0<=gy<h) or g[gy,gx]!=0:break
   cells.add((gx,gy))
 return len(cells-seen),cells
