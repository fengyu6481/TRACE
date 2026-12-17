"""Register the current stationary robot pose and RGB-D evidence; no publishers."""
import argparse,collections,json,math,pathlib,time,hashlib
import cv2,numpy as np,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image,CameraInfo,CompressedImage
from tf2_ros import Buffer,TransformListener
from cv_bridge import CvBridge
from trace_autonomy.perception import detect_blocks
import baseline as b

p=argparse.ArgumentParser();p.add_argument('--id',choices=['P1','P1B'],default='P1');p.add_argument('--seconds',type=float,default=20);p.add_argument('--sample-label');args=p.parse_args()
if not 10<=args.seconds<=40:raise ValueError('seconds must be between 10 and 40')
r=b.session();meta=json.loads((r/'manifest.json').read_text());point_folder=r/'observation_points';out=point_folder/args.id
if args.sample_label:
 if not all(c.isalnum() or c in '_-' for c in args.sample_label):raise ValueError('invalid sample label')
 out=out/args.sample_label
elif args.id=='P1B':out=out/time.strftime('sample_%Y%m%d_%H%M%S')
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
last=state.get('last',{});gate=last.get('/trace/gate_state',{});motors=last.get('/ros_robot_controller/set_motor',{});cmd=last.get('/trace/driver_cmd',{})
fresh=time.time()-state.get('stamp',0)<4 and all(0<=state['stamp']-v.get('time',0)<2 for v in (gate,motors,cmd))
parked=fresh and gate.get('armed') is False and len(motors.get('motor_rps',[]))==4 and all(abs(v[1])<1e-9 for v in motors['motor_rps']) and all(abs(cmd.get(k,1))<1e-9 for k in ('linear_x','linear_y','angular_z'))
if not parked:raise RuntimeError('fresh disarmed zero-command evidence required')
if args.id=='P1B' and (point_folder/'P1B.json').exists():raise RuntimeError('P1B is already registered; refusing to overwrite it')
out.mkdir(parents=True,exist_ok=False)
rclpy.init();n=rclpy.create_node('stationary_observation_registration',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);bridge=CvBridge()
colors=collections.deque(maxlen=16);depths=collections.deque(maxlen=40);infos=collections.deque(maxlen=40);native=[]
subs=[n.create_subscription(Image,'/trace/rgb/image_raw',colors.append,qos_profile_sensor_data),
 n.create_subscription(Image,'/trace/depth/image_raw',depths.append,QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)),
 n.create_subscription(CameraInfo,'/trace/rgb/camera_info',infos.append,qos_profile_sensor_data),
 n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',lambda m:native.__setitem__(slice(None),[m]),qos_profile_sensor_data)]
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def serial_transform(t):
 q=t.rotation;return dict(translation=[t.translation.x,t.translation.y,t.translation.z],rotation_xyzw=[q.x,q.y,q.z,q.w])
rows=[];last_stamp=0.;skips=collections.Counter();start=time.monotonic()
try:
 while time.monotonic()-start<args.seconds:
  rclpy.spin_once(n,timeout_sec=.02)
  if not colors or not depths or not infos:continue
  color=colors[-1]
  if stamp(color)==last_stamp:continue
  dep=min(depths,key=lambda m:abs(stamp(m)-stamp(color)));info=min(infos,key=lambda m:abs(stamp(m)-stamp(color)))
  if abs(stamp(dep)-stamp(color))>.05:skips['depth_sync']+=1;continue
  age=n.get_clock().now().nanoseconds*1e-9-stamp(color)
  if not 0<=age<.5:skips['stale_image']+=1;continue
  try:
   base=tf.lookup_transform('map','base_footprint',rclpy.time.Time.from_msg(color.header.stamp))
   camera=tf.lookup_transform('map',color.header.frame_id,rclpy.time.Time.from_msg(color.header.stamp))
  except Exception:skips['acquisition_tf']+=1;continue
  im=bridge.imgmsg_to_cv2(color,'bgr8');raw=bridge.imgmsg_to_cv2(dep,'passthrough');depth=raw.astype(np.float32)*(.001 if dep.encoding=='16UC1' else 1.)
  if im.shape[:2]!=raw.shape[:2] or (info.width,info.height)!=(im.shape[1],im.shape[0]) or color.header.frame_id!=dep.header.frame_id:skips['geometry_mismatch']+=1;continue
  last_stamp=stamp(color);index=len(rows);filename='frame_%03d'%index
  q=base.transform.rotation;position=base.transform.translation;pose=[position.x,position.y,2*math.atan2(q.z,q.w)]
  detections=detect_blocks(im,depth,info,camera);hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
  mask=cv2.inRange(hsv,(0,100,35),(12,255,255))|cv2.inRange(hsv,(168,100,35),(179,255,255));candidates=[]
  count,labels,stats,centroids=cv2.connectedComponentsWithStats(mask)
  for label in range(1,count):
   x,y,w,h,area=[int(v) for v in stats[label]]
   if area<8:continue
   z=depth[(labels==label)&np.isfinite(depth)&(depth>.3)&(depth<3.)]
   candidates.append(dict(bbox=[x,y,w,h],pixels=area,valid_depth_pixels=len(z),depth_median=float(np.median(z)) if len(z) else None))
  row=dict(stamp=stamp(color),received_at=time.time(),rgb_depth_skew=stamp(dep)-stamp(color),age_at_capture=age,
   pose_map=pose,camera_frame=color.header.frame_id,camera_transform_map=serial_transform(camera.transform),
   intrinsics=list(info.k),distortion=list(info.d),rgb_size=[im.shape[1],im.shape[0]],depth_encoding=dep.encoding,
   detector='existing trace_autonomy.perception.detect_blocks unchanged; calibration pending',
   detections=detections,red_candidates=candidates,visibility_calibrated=False,
   observation_state='VISIBLE_TARGET' if any(d['color']=='red' for d in detections) else 'UNOBSERVABLE',
   state_scope='supervised calibration sample; no clear-no-target inference',
   rgb=str(out/(filename+'.jpg')),depth=str(out/(filename+'_depth.npy')))
  cv2.imwrite(row['rgb'],im);np.save(row['depth'],raw);np.save(out/(filename+'_bgr.npy'),im)
  annotated=im.copy()
  for d in candidates:
   x,y,w,h=d['bbox'];cv2.rectangle(annotated,(x,y),(x+w,y+h),(0,165,255),1)
  for d in detections:
   x,y,w,h=d['bbox'];cv2.rectangle(annotated,(x,y),(x+w,y+h),(0,230,0),2)
  cv2.imwrite(str(out/(filename+'_analysis.jpg')),cv2.resize(annotated,None,fx=2,fy=2))
  b.save(out/(filename+'.json'),row);rows.append(row)
 if native:(out/'native_camera.jpg').write_bytes(bytes(native[-1].data))
finally:n.destroy_node();rclpy.try_shutdown()
if len(rows)<5:
 b.save(out/'registration_failed.json',dict(frames=len(rows),skips=dict(skips)));raise RuntimeError('insufficient synchronized samples')
poses=np.array([row['pose_map'] for row in rows]);poses[:,2]=np.unwrap(poses[:,2]);pose=np.median(poses,axis=0).tolist();pose[2]=math.atan2(math.sin(pose[2]),math.cos(pose[2]));pp=np.ptp(poses,axis=0).tolist()
point=dict(id=args.id,map_id=meta['map_id'],frame='map',pose=pose,registered_at=time.time(),
 coordinate_basis='current stationary chassis pose with prior-assisted scan localization and live AMCL',
 multi_frame_samples=len(rows),observed_position_peak_to_peak=pp,independent_metric_calibration=False,
 navigation_verified=False,visibility_calibrated=False,expected_region_pending=True,backup_pose=None,
 boundary_binding_verified=False,stationary_pose_stable=pp[0]<=.02 and pp[1]<=.02 and pp[2]<=math.radians(2),
 representative_image=rows[len(rows)//2]['rgb'],sampling_evidence=str(out),
 red_detected_frames=sum(any(d['color']=='red' for d in row['detections']) for row in rows),
 sample_scope='stationary supervised capture; not navigation arrival or autonomous search success')
visible_required=5 if args.id=='P1B' else 0
registration_passed=(point['stationary_pose_stable'] if args.id=='P1B' else True) and point['red_detected_frames']>=visible_required
b.save(out/'sampling_summary.json',dict(point=point,skips=dict(skips),frames=len(rows),registration_passed=registration_passed,
 visible_frames_required=visible_required,negative_state='UNOBSERVABLE until region/visibility calibration'))
write_record=registration_passed and (args.id=='P1B' or not args.sample_label)
if write_record:
 canonical=point_folder/(args.id+'.json')
 if args.id=='P1B':
  point.update(display_name='P1B',parent_point='P1A',role='paired_backup_for_P1',visibility_verified=True,
   visibility_basis='red target detected in at least five synchronized RGB-D frames',arrival_view_verified=False)
 b.save(canonical,point)
 if args.id=='P1B':
  registry_path=b.BASE.parent/'observation_points_current.json';registry=json.loads(registry_path.read_text())
  if registry.get('map_id')!=meta['map_id']:raise RuntimeError('registry and P1B map identities disagree')
  registry['updated_at']=time.time();registry['version']='20261120_P1A_P1B_registry_v1'
  registry['points']=[item for item in registry.get('points',[]) if item.get('id')!='P1B']
  registry['points'].append(dict(id='P1B',canonical_record=str(canonical),map_id=point['map_id'],frame=point['frame'],
   pose=point['pose'],parent_point='P1A',role='paired_backup_for_P1',record_type='registered_stationary_observation',
   visibility_verified=True,red_detected_frames=point['red_detected_frames'],navigation_verified=False,
   independent_metric_calibration=False,arrival_view_verified=False,evidence_directory=str(out)))
  registry['backup_candidates']=[dict(id='P1B',proposal=str(point_folder/'P1B_proposal.json'),registered=True,
   canonical_record=str(canonical),navigation_verified=False,visibility_verified=True)]
  registry['navigation_verified']=False;registry['registration_only']=True
  b.save(registry_path,registry);b.save(point_folder/'observation_points.json',registry)
 if write_record:
  meta.update(observation_points_deferred=False,observation_registration_status='P1B_stationary_visible_candidate_registered' if args.id=='P1B' else 'P1_candidate_region_pending')
  if args.id=='P1B':meta['p1b_record']=str(canonical)
  b.save(r/'manifest.json',meta)
print(json.dumps(dict(point=point,registration_passed=registration_passed,visible_frames_required=visible_required,
 canonical_record=str(point_folder/(args.id+'.json')) if write_record else None,evidence_directory=str(out))),flush=True)
