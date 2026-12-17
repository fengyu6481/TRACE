"""Explain existing red-block gates on saved samples, never relax them."""
import argparse,json,cv2,numpy as np
import baseline as b
from trace_autonomy.perception import rotation
from types import SimpleNamespace as NS
p=argparse.ArgumentParser();p.add_argument('--sample-label',default='');a=p.parse_args()
folder=b.session()/'observation_points'/'P1'
if a.sample_label:
 if not all(c.isalnum() or c in '_-' for c in a.sample_label):raise ValueError('invalid label')
 folder=folder/a.sample_label
rows=[]
for f in sorted(folder.glob('frame_[0-9][0-9][0-9].json')):
 d=json.loads(f.read_text());raw_rgb=f.with_name(f.stem+'_bgr.npy');im=np.load(raw_rgb) if raw_rgb.exists() else cv2.imread(d['rgb']);depth=np.load(d['depth']).astype(float)*(.001 if d['depth_encoding']=='16UC1' else 1.)
 hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);mask=cv2.inRange(hsv,(0,100,35),(12,255,255))|cv2.inRange(hsv,(168,100,35),(179,255,255))
 count,labels,stats,_=cv2.connectedComponentsWithStats(mask);cs=[]
 for label in range(1,count):
  x,y,w,h,area=[int(v) for v in stats[label]]
  if area<8 or y<120:continue
  failed=[];c=dict(bbox=[x,y,w,h],area=area)
  if area<35:failed.append('area_below35')
  if min(w,h)<5:failed.append('dimension_below5')
  if area/(w*h)<.4:failed.append('fill_below0.4')
  if not .35<w/h<2.8:failed.append('aspect')
  inside=cv2.erode((labels==label).astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
  vv,uu=np.where(inside & np.isfinite(depth)&(depth>.3)&(depth<2.5));c.update(eroded_pixels=int(inside.sum()),valid_eroded_depth_pixels=len(vv))
  if len(vv)<12:failed.append('fewer_than12_valid_inner_depth_pixels')
  if len(vv):
   zs=depth[vv,uu];z=float(np.median(zs));mad=float(np.median(np.abs(zs-z)));good=np.abs(zs-z)<max(.025,3*mad)
   if good.sum()<12 or mad>.04:failed.append('depth_consistency')
   k=np.array(d['intrinsics']).reshape(3,3);u=float(np.median(uu[good]));v=float(np.median(vv[good]))
   xy=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,np.array(d['distortion']))[0,0]
   q=NS(**dict(zip(('x','y','z','w'),d['camera_transform_map']['rotation_xyzw'])))
   world=rotation(q)@np.array([xy[0]*z,xy[1]*z,z])+np.array(d['camera_transform_map']['translation']);size=max(w,h)*z/k[0,0]
   if not .012<=size<=.09:failed.append('physical_size')
   if not -.04<=world[2]<=.13:failed.append('height')
   c.update(depth=z,depth_mad=mad,size_m=size,position_map=world.tolist())
  c['failed_gates']=failed;cs.append(c)
 rows.append(dict(frame=f.name,replay_basis='lossless raw RGB' if raw_rgb.exists() else 'lossy saved JPEG; gate diagnosis approximate',candidates=cs,accepted=d['detections']))
b.save(folder/'detector_gate_audit.json',dict(detector_changed=False,frames=rows))
print(json.dumps(rows[len(rows)//2] if rows else dict(error='no frames')))
