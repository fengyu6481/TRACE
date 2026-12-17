"""Save visually surveyed marker centers, view directions, and raw evidence."""
import json,math,pathlib,time
import cv2,numpy as np
from scipy.spatial.transform import Rotation
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text())
def project(record,pixel):
 k=np.array(record['intrinsics']);d=np.array(record['distortion']);rot=np.array(record['camera_rotation_map']);tr=np.array(record['camera_translation_map'])
 xy=cv2.undistortPoints(np.asarray(pixel,np.float32).reshape(1,1,2),k,d).reshape(2);ray=rot@np.r_[xy,1.]
 if ray[2]>=-.02:raise ValueError('ray does not meet floor')
 return tr-ray*tr[2]/ray[2]
def bottle_candidates(record,im):
 hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);mask=cv2.inRange(hsv,np.array([85,45,55]),np.array([135,255,255]));mask[:int(len(mask)*.45)]=0
 mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8));cs,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);candidates=[]
 for contour in cs:
  x,y,w,h=cv2.boundingRect(contour)
  if cv2.contourArea(contour)<8 or h<7 or w>40 or x<=1 or x+w>=im.shape[1]-1:continue
  p=project(record,[x+w/2,y+h]);candidates.append(dict(xyz=p.tolist(),pixel=[x+w/2,y+h],bbox=[x,y,w,h]))
 return candidates
def select(folder,prefix,condition):
 rows=[]
 for path in sorted(folder.glob('frame_*.json')):
  record=json.loads(path.read_text());im=cv2.imread(str(path.with_suffix('.jpg')))
  if im is None:continue
  for marker in record['markers']:
   if marker['clipped'] or marker['area']<35 or not condition(record,marker):continue
   bottles=bottle_candidates(record,im)
   valid=[o for o in bottles if .25<np.linalg.norm(np.array(o['xyz'][:2])-marker['target_xy'])<.90]
   if not valid:continue
   bottle=min(valid,key=lambda o:abs(np.linalg.norm(np.array(o['xyz'][:2])-marker['target_xy'])-.55))
   rows.append(dict(record=str(path),image=str(path.with_suffix('.jpg')),stamp=record['stamp'],marker=marker,bottle=bottle,position=marker['target_xy']))
 if len(rows)<5:raise RuntimeError(prefix+' lacks consistent multi-frame visual observations')
 xy=np.asarray([x['position'] for x in rows]);center=np.median(xy,axis=0);keep=np.linalg.norm(xy-center,axis=1)<.04;rows=[row for row,valid in zip(rows,keep) if valid];xy=xy[keep]
 if len(rows)<5:raise RuntimeError(prefix+' unstable image-plane survey')
 bottles=np.array([row['bottle']['xyz'][:2] for row in rows]);bc=np.median(bottles,axis=0);yaw=math.atan2(bc[1]-center[1],bc[0]-center[0]);best=min(rows,key=lambda row:np.linalg.norm(np.array(row['position'])-center))
 output=dict(id=prefix,map_id=meta['map_id'],frame='map',pose=[*center.tolist(),yaw],bottle_xy=bc.tolist(),
   coordinate_basis='calibrated_camera_floor_intersection_in_locally_scan_anchored_map',
   independent_metric_calibration=False,navigation_verified=False,surveyed_at=time.time(),multi_frame_samples=len(rows),
   observed_position_peak_to_peak=np.ptp(xy,axis=0).tolist(),ground_depth_return='not reliable; using calibrated floor-plane rays',
   evidence=rows,representative_image=best['image'])
 annotated=cv2.imread(best['image']);m=best['marker'];u,v=m['pixel'];bp=best['bottle']['pixel']
 cv2.circle(annotated,(round(u),round(v)),4,(0,0,255),-1);cv2.arrowedLine(annotated,(round(u),round(v)),tuple(round(x) for x in bp),(0,210,0),2)
 cv2.putText(annotated,prefix+' center -> camera direction',(8,20),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,240),1)
 out=r/'observation_points';out.mkdir(exist_ok=True);cv2.imwrite(str(out/(prefix+'_visual_evidence.jpg')),cv2.resize(annotated,None,fx=2,fy=2));b.save(out/(prefix+'.json'),output);return output
initial=r/'visual_markers'
p1=select(initial,'P1',lambda rec,m:rec['received_at']<1794818720 and 110<m['pixel'][0]<170 and m['pixel'][1]>205)
folders=sorted(r.glob('visual_markers_*'))
if not folders:raise RuntimeError('no corrected local visual survey')
p2=select(folders[-1],'P2',lambda rec,m:rec.get('coordinate_basis')=='scan_anchored_checked_odometry' and 175<m['pixel'][0]<235 and 175<m['pixel'][1]<210)
out=r/'observation_points';result=dict(map_id=meta['map_id'],coordinate_scope=meta['local_anchor_scope'],points=[{k:v for k,v in p.items() if k!='evidence'} for p in (p1,p2)],navigation_verified=False)
b.save(out/'observation_points.json',result);b.save(b.BASE.parent/'observation_points_current.json',result)
print(json.dumps(result),flush=True)
