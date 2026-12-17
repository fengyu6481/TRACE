"""Select candidate alternate views; no deployment, arming or motion."""
import json,math,pathlib,time
import cv2,numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import baseline as b
from region_geometry import polygon,segment_safe,distance

r=b.session();meta=json.loads((r/'manifest.json').read_text());folder=r/'observation_points';p1=json.loads((folder/'P1.json').read_text())
audit=json.loads((r/'current_map_pose_audit.json').read_text())
if audit['map_id']!=meta['map_id'] or not audit['current_disarmed_zero_commands_verified'] or not -2<=time.time()-audit['at']<180:raise RuntimeError('fresh current pose audit required')
pose=np.array(audit['current_map_pose']);positive=json.loads((folder/'P1/positive_calibration.json').read_text());target=np.array(positive['target_position_map_estimate'][:2])
mp=pathlib.Path(meta['reference_manifest']).parent;mm=json.loads((mp/'manifest.json').read_text());grid=json.loads((mp/'raw_grid.json').read_text());g=np.array(grid['data']).reshape(grid['height'],grid['width']);res=grid['resolution'];origin=np.array(grid['origin'])
old_polygon=np.array(mm['allowed_polygon']);anchor=np.array(mm['map_from_odom']);c,s=np.cos(anchor[2]),np.sin(anchor[2]);tilted=old_polygon@np.array([[c,s],[-s,c]])+anchor[:2]
region=dict(confirmed=True,frame='odom',allowed_polygon=tilted.tolist(),robot_radius=.30)
polygon(region);free=distance_transform_edt(g==0)*res-res/math.sqrt(2)
cal=folder/'P1/occluded_reference';f=sorted(cal.glob('frame_[0-9][0-9][0-9].json'))[8];row=json.loads(f.read_text());dep=np.load(row['depth']).astype(float)*.001
vv,uu=np.indices(dep.shape);mask=(uu>=127)&(uu<217)&(vv>=137)&(vv<212)&(dep>.3)&(dep<.84)
xy=cv2.undistortPoints(np.stack((uu[mask],vv[mask]),axis=1).astype(np.float32).reshape(-1,1,2),np.array(row['intrinsics']).reshape(3,3),np.array(row['distortion'])).reshape(-1,2)
cloud=np.column_stack((xy*dep[mask,None],dep[mask]));t=row['camera_transform_map'];world=cloud@Rotation.from_quat(t['rotation_xyzw']).as_matrix().T+np.array(t['translation'])
obstacle=world[:,:2][::3]
c,s=np.cos(pose[2]),np.sin(pose[2]);rot=np.array([[c,s],[-s,c]])
def clearance(points):
 ix=np.floor((points-origin)/res).astype(int);valid=(ix[:,0]>=0)&(ix[:,0]<g.shape[1])&(ix[:,1]>=0)&(ix[:,1]<g.shape[0])
 return float(np.min(free[ix[:,1],ix[:,0]])) if valid.all() else -1.
def ray_clear(a,z):
 ab=z-a;tt=np.clip((obstacle-a)@ab/(ab@ab),0.,1.);dist=np.linalg.norm(obstacle-(a+tt[:,None]*ab),axis=1)
 return float(dist.min())
baseangle=math.atan2(target[1]-pose[1],target[0]-pose[0]);candidates=[]
for side in ('right','left'):
 for lateral in (.4,.5,.6,.7,.8,.9,1.0,1.1):
  for forward in (0.,.15,.3,.45,.6,.75):
   offset=np.array([forward,(-1 if side=='right' else 1)*lateral]);xy=offset@rot+pose[:2];yaw=math.atan2(target[1]-xy[1],target[0]-xy[0]);path=np.linspace(pose[:2],xy,max(2,int(np.linalg.norm(offset)/.02)+1))
   mapgap=clearance(path);regionok=segment_safe(region,pose[:2].tolist(),xy.tolist(),radius=.33);supportgap=float(np.min(np.linalg.norm(path-target,axis=1)))
   raygap=ray_clear(xy,target);delta=abs(math.atan2(math.sin(yaw-baseangle),math.cos(yaw-baseangle)));range_=float(np.linalg.norm(target-xy))
   okay=bool(mapgap>=.34 and regionok and supportgap>=.50 and raygap>=.07 and .6<=range_<=1.5 and delta>=math.radians(25))
   candidates.append(dict(side=side,offset_chassis_m=offset.tolist(),pose_map=[float(xy[0]),float(xy[1]),yaw],map_path_clearance_m=mapgap,nominal_tilted_region_path_ok=regionok,target_support_path_clearance_m=supportgap,observed_screen_ray_clearance_m=raygap,view_angle_change_deg=math.degrees(delta),target_distance_m=range_,geometric_candidate=okay,cost=float(np.linalg.norm(offset))+.15*abs(range_-.92)))
valid=sorted([x for x in candidates if x['geometric_candidate']],key=lambda x:x['cost']);selected=valid[0] if valid else None
proposal=dict(at=time.time(),id='P1B',role='paired_backup_for_P1',map_id=meta['map_id'],parent_point='P1',anchor_pose_map=pose.tolist(),anchor_source=str(r/'current_map_pose_audit.json'),target_region='same support and target neighborhood as P1',status='candidate_only',selected=selected,all_candidates=candidates,
 nominal_tilted_polygon_map=tilted.tolist(),nominal_boundary_basis='saved original odom polygon transformed by final map_from_odom; user now accepts this tilted footprint as nominal activity area',
 boundary_binding_verified=False,independent_metric_calibration=False,navigation_verified=False,visibility_verified=False,motion_permitted=False,deployed=False,
 screening_scope='saved occupancy, stored P1 pose and sampled paper screen only; current floor marker and real view confirmation still required')
b.save(folder/'P1B_proposal.json',proposal)
p1['backup_point_candidate']='P1B';p1['backup_point_proposal']=str(folder/'P1B_proposal.json');b.save(folder/'P1.json',p1)
meta.update(next_point_role='P1 paired backup',boundary_preference='user accepts previous tilted activity region as nominal; focus on backup selection',calibration_next_stage='physically mark P1B candidate and verify alternate view; no motion yet');b.save(r/'manifest.json',meta)
im=np.full((*g.shape,3),205,np.uint8);im[g==0]=250;im[g>=65]=25;scale=5;im=cv2.flip(cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST),0)
def pt(xy):return int(round((xy[0]-origin[0])/res*scale)),im.shape[0]-1-int(round((xy[1]-origin[1])/res*scale))
cv2.polylines(im,[np.array([pt(x) for x in tilted],np.int32)],True,(210,100,0),2)
cv2.circle(im,pt(target),5,(0,0,230),-1);cv2.putText(im,'target region',pt(target+np.array([.05,.06])),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,200),1)
for label,ps,color in [('P1',pose,(0,140,0))]+([('P1B proposal',selected['pose_map'],(0,160,255))] if selected else []):
 xy=np.array(ps[:2]);cv2.circle(im,pt(xy),6,color,-1);cv2.arrowedLine(im,pt(xy),pt(xy+.35*np.array([math.cos(ps[2]),math.sin(ps[2])])),color,2);cv2.line(im,pt(xy),pt(target),color,1);cv2.putText(im,label,pt(xy+np.array([.04,.08])),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1)
for v in obstacle[::10]:cv2.circle(im,pt(v),1,(180,0,180),-1)
cv2.putText(im,'CANDIDATE ONLY - NOT REGISTERED',(15,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,200),2);cv2.imwrite(str(folder/'P1B_proposal.png'),im)
print(json.dumps(dict(selected=selected,valid_candidates=len(valid),proposal=str(folder/'P1B_proposal.json'),preview=str(folder/'P1B_proposal.png'),deployed=False,motion_permitted=False)))
