import cv2,numpy as np,math
cv2.setNumThreads(1)
from .planning import yaw

def rotation(q):
 x,y,z,w=q.x,q.y,q.z,q.w
 return np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])

def detect_blocks(bgr,depth,info,transform):
 hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
 h,w=bgr.shape[:2];out=[]
 if depth.shape!=(h,w):return out
 masks={
  'red':cv2.inRange(hsv,(0,100,35),(12,255,255))|cv2.inRange(hsv,(168,100,35),(179,255,255)),
  'green':cv2.inRange(hsv,(35,35,25),(88,255,255)),
  'blue':cv2.inRange(hsv,(90,80,30),(125,255,255))}
 for color,mask in masks.items():
  count,labels,stats,centroids=cv2.connectedComponentsWithStats(mask)
  accepted=[]
  for label in range(1,count):
   x,y,bw,bh,area=stats[label]
   if area<35 or min(bw,bh)<5 or area/(bw*bh)<.4 or not .35<bw/bh<2.8:continue
   if x<=1 or y<=1 or x+bw>=w-1 or y+bh>=h-1:continue
   inside=cv2.erode((labels==label).astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
   vv,uu=np.where(inside & np.isfinite(depth) & (depth>.3)&(depth<2.5))
   if len(vv)<12:continue
   zs=depth[vv,uu];z=float(np.median(zs));mad=float(np.median(np.abs(zs-z)))
   good=np.abs(zs-z)<max(.025,3*mad)
   if good.sum()<12 or mad>.04:continue
   u=float(np.median(uu[good]));v=float(np.median(vv[good]))
   k=np.array(info.k).reshape(3,3)
   xy=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,np.array(info.d))[0,0]
   p=np.array([xy[0]*z,xy[1]*z,z])
   # Physical size rejects similarly colored bins, walls and office furniture.
   size=max(bw,bh)*z/k[0,0]
   if not .012<=size<=.09:continue
   t=transform.transform.translation
   world=rotation(transform.transform.rotation)@p+np.array([t.x,t.y,t.z])
   if not -.04<=world[2]<=.13:continue
   accepted.append(dict(color=color,position=world.tolist(),sigma=max(.06,mad*3),bbox=[int(x),int(y),int(bw),int(bh)],pixel=[u,v],depth=z,depth_mad=mad,depth_pixels=int(good.sum()),size_estimate=size))
  # One physical block per color; competing plausible detections are ambiguous.
  if len(accepted)==1:out.extend(accepted)
 return out
