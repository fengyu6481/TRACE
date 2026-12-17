"""Preview a user-measured local rectangle; never deploy a region or arm motors."""
import argparse,hashlib,json,math,pathlib,time
import cv2,numpy as np,rclpy
from rclpy.parameter import Parameter
from tf2_ros import Buffer,TransformListener
from scipy.ndimage import distance_transform_edt
import baseline as b
from region_geometry import polygon,segment_safe

def transform(points,pose):
 c,s=math.cos(pose[2]),math.sin(pose[2]);return np.asarray(points)@np.array([[c,s],[-s,c]])+np.asarray(pose[:2])

def prepare(args):
 distances=[args.front,args.back,args.left,args.right]
 if not all(math.isfinite(x) and .38<=x<=10 for x in distances):raise ValueError('all measured center-to-edge distances must be finite, at least 0.38m, at most 10m')
 r=b.session();meta=json.loads((r/'manifest.json').read_text());p=r/'observation_points'/'P1'
 query="import json,pathlib,time;h=json.loads(pathlib.Path("+repr(meta['robot_runtime']+'/robot_health.json')+").read_text());print(json.dumps(dict(now=time.time(),h=h)))"
 state=json.loads(b.remote_python(query));health=state['h'];last=health['last']
 if not 0<=state['now']-health['stamp']<4 or last['/trace/gate_state']['armed']:raise RuntimeError('fresh disarmed evidence required')
 if any(abs(x[1])>1e-9 for x in last['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('nonzero motor command')
 rclpy.init();node=rclpy.create_node('p1_boundary_measurement_snapshot',parameter_overrides=[Parameter('use_sim_time',value=True)])
 tf=Buffer();listener=TransformListener(tf,node);samples=[];seen=set()
 try:
  end=time.monotonic()+6
  while time.monotonic()<end:
   rclpy.spin_once(node,timeout_sec=.02)
   try:
    o=tf.lookup_transform('odom','base_footprint',rclpy.time.Time());stamp=o.header.stamp;key=(stamp.sec,stamp.nanosec)
    if key in seen:continue
    age=node.get_clock().now().nanoseconds*1e-9-(stamp.sec+stamp.nanosec*1e-9)
    if not 0<=age<.3:continue
    m=tf.lookup_transform('map','base_footprint',rclpy.time.Time.from_msg(stamp));pair=[]
    for t in (o.transform,m.transform):
     q=t.rotation;pair.append([t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
    samples.append(pair);seen.add(key)
   except Exception:continue
 finally:node.destroy_node();rclpy.try_shutdown()
 if len(samples)<20:raise RuntimeError('insufficient fresh matched transforms')
 ar=np.asarray(samples);ar[:,:,2]=np.unwrap(ar[:,:,2],axis=0);pp=np.ptp(ar,axis=0)
 if np.any(pp[:,:2]>.02) or np.any(pp[:,2]>math.radians(2)):raise RuntimeError('pose snapshot unstable; preserve disarmed state')
 odom,map_pose=np.median(ar,axis=0);anchor=json.loads((p.parent/'P1.json').read_text())['pose']
 if math.dist(map_pose[:2],anchor[:2])>.03 or abs(math.atan2(math.sin(map_pose[2]-anchor[2]),math.cos(map_pose[2]-anchor[2])))>.035:raise RuntimeError('current chassis no longer matches calibrated P1; re-register')
 local=[[-args.back,-args.right],[args.front,-args.right],[args.front,args.left],[-args.back,args.left]]
 odom_poly=transform(local,odom).tolist();map_poly=transform(local,map_pose).tolist();version='P1_measurement_'+str(time.time_ns())
 region=dict(confirmed=True,frame='odom',allowed_polygon=odom_poly,robot_radius=.30,session_id=meta['session_id'],region_version=version,
  source='user-measured center-to-edge distances aligned with current stationary chassis heading',motion_permitted=False,physical_edges_are_obstacles=False)
 polygon(region)
 reference=pathlib.Path(meta['reference_manifest']).parent;grid=json.loads((reference/'raw_grid.json').read_text());g=np.array(grid['data']).reshape(grid['height'],grid['width']);res=grid['resolution'];origin=np.array(grid['origin'])
 # Unknown cells and non-free cells both prohibit a candidate footprint.
 clearance=distance_transform_edt(g==0)*res-res/math.sqrt(2)
 target=np.array(json.loads((p/'positive_calibration.json').read_text())['target_position_map_estimate'][:2]);candidates=[]
 for sign,name in [(1,'left'),(-1,'right')]:
  for lateral in (.4,.5,.6):
   offset=[0.,sign*lateral];xy=transform([offset],map_pose)[0];oo=transform([offset],odom)[0]
   yaw=math.atan2(target[1]-xy[1],target[0]-xy[0]);cell=np.floor((xy-origin)/res).astype(int)
   inside=0<=cell[0]<grid['width'] and 0<=cell[1]<grid['height'];gap=float(clearance[cell[1],cell[0]]) if inside else None
   region_ok=segment_safe(region,odom[:2].tolist(),oo.tolist(),radius=.38)
   # Sample the entire path, not just its endpoint, against known-free map clearance.
   steps=np.linspace(map_pose[:2],xy,max(2,int(lateral/(res/2))+1));path_cells=np.floor((steps-origin)/res).astype(int)
   inmap=np.all((path_cells[:,0]>=0)&(path_cells[:,0]<grid['width'])&(path_cells[:,1]>=0)&(path_cells[:,1]<grid['height']))
   map_ok=bool(inmap and np.all(clearance[path_cells[:,1],path_cells[:,0]]>=.38))
   target_ok=bool(np.all(np.linalg.norm(steps-target,axis=1)>=.50))
   candidates.append(dict(id='P1_backup_proposal_'+name+'_'+str(lateral),pose_map=[float(xy[0]),float(xy[1]),yaw],pose_odom_xy=oo.tolist(),lateral_offset_m=sign*lateral,
    measured_boundary_segment_ok=region_ok,known_free_map_segment_ok=map_ok,target_support_clearance_ok=target_ok,map_endpoint_clearance_m=gap,
    geometric_candidate_only=bool(region_ok and map_ok and target_ok),registered=False,visibility_verified=False,navigation_verified=False))
 report=dict(at=time.time(),session_id=meta['session_id'],map_id=meta['map_id'],version=version,measured_center_to_edges_m=dict(front=args.front,back=args.back,left=args.left,right=args.right),
  local_frame='current chassis x forward, y left',anchor_pose_odom=odom.tolist(),anchor_pose_map=map_pose.tolist(),matched_samples=len(samples),pose_peak_to_peak=pp.tolist(),
  measured_polygon_map=map_poly,proposed_region_odom=region,backup_candidates=candidates,motion_permitted=False,deployed=False,
  not_physical_truth='map pose is localization estimate; physical tape measurements define local boundary, no global metric claim',
  pending=['user review of preview and next point role','fresh static localization check','motion gate and path preflight before a separately bounded supervised movement'])
 out=r/('boundary_proposal_'+version);out.mkdir(exist_ok=False);b.save(out/'proposal.json',report)
 im=np.full((*g.shape,3),205,np.uint8);im[g==0]=250;im[g>=65]=25;scale=5;im=cv2.flip(cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST),0)
 def pixel(xy):return round((xy[0]-origin[0])/res*scale),im.shape[0]-1-round((xy[1]-origin[1])/res*scale)
 cv2.polylines(im,[np.array([pixel(x) for x in map_poly],np.int32)],True,(0,0,230),2)
 for name,pose,color in [('P1',map_pose,(0,160,0))]+[(c['id'],c['pose_map'],(220,140,0) if c['geometric_candidate_only'] else (100,100,180)) for c in candidates]:
  xy=pose[:2];cv2.circle(im,pixel(xy),5,color,-1);cv2.arrowedLine(im,pixel(xy),pixel(np.array(xy)+.25*np.array([math.cos(pose[2]),math.sin(pose[2])])),color,2)
 cv2.putText(im,'PROPOSAL ONLY - NO MOTION',(15,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,230),2);cv2.imwrite(str(out/'preview.png'),im)
 print(json.dumps(dict(proposal=str(out/'proposal.json'),preview=str(out/'preview.png'),geometric_candidates=[c for c in candidates if c['geometric_candidate_only']],deployed=False,motion_permitted=False)))

if __name__=='__main__':
 p=argparse.ArgumentParser()
 for field in ('front','back','left','right'):p.add_argument('--'+field,type=float,required=True)
 prepare(p.parse_args())
