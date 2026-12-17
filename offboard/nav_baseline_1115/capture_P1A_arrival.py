"""Fresh stopped RGB-D evidence linked to a successful observation-point visit."""
import argparse,collections,json,math,time,pathlib
import cv2,numpy as np,rclpy
from cv_bridge import CvBridge
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image,CameraInfo,CompressedImage
from tf2_ros import Buffer,TransformListener
import baseline as b
parser=argparse.ArgumentParser()
parser.add_argument('--point', choices=['P1A', 'P1B', 'P2A', 'P2B', 'P3A', 'P3B'], default='P1A')
parser.add_argument('--label')
parser.add_argument('--attempt',type=int,choices=[1,2],default=1)
parser.add_argument('--search-geometry', action='store_true')
parser.add_argument('--allow-outside-acceptance',action='store_true',
                    help='capture parked evidence after mission correction attempts are exhausted')
parser.add_argument('--frame-count', type=int, choices=[3])
args=parser.parse_args()
r=b.session();m=json.loads((r/'manifest.json').read_text());point=r/'observation_points'/(args.point+'.json');p=json.loads(point.read_text())
label=args.label or args.point+'_current_epoch'
if not all(c.isalnum() or c in '_-' for c in label):raise ValueError('invalid goal label')
goals=sorted(r.glob('goal_*_'+label+'/result.json'))
if not goals:raise RuntimeError('no matching current-epoch visit')
gp=goals[-1];g=json.loads(gp.read_text())
if ((not args.allow_outside_acceptance and (not g.get('passed') or g.get('action_status')!=4))
    or (g['map_id'],g['session_id'])!=(m['map_id'],m['session_id'])
    or (p['map_id'],p['session_id'])!=(m['map_id'],m['session_id'])
    or not np.allclose(g['target'],p['pose'],rtol=0,atol=1e-5)):
 raise RuntimeError('successful current-map Nav2 visit required')
def parked():
 health_path = m['robot_runtime'] + '/robot_health.json'
 robot_now,h=json.loads(b.remote_python(
  'import json,pathlib,time; '
  'h=json.loads(pathlib.Path('+repr(health_path)+').read_text()); '
  'print(json.dumps([time.time(),h]))'))
 v=h['last'];mot=v['/ros_robot_controller/set_motor'];gate=v['/trace/gate_state'];cmd=v['/trace/driver_cmd']
 if not 0<=robot_now-h['stamp']<=3 or gate['armed'] or any(not 0<=h['stamp']-x['time']<2 for x in (gate,mot,cmd)) or len(mot['motor_rps'])!=4 or any(abs(x[1])>1e-9 for x in mot['motor_rps']) or any(abs(cmd[k])>1e-9 for k in ('linear_x','linear_y','angular_z')):
  raise RuntimeError('fresh disarmed zero-motor evidence required')
 return h
h=parked()
out=gp.parent/('observation' if args.attempt==1 else 'observation_retry')
out.mkdir(exist_ok=False)
b.save(out/'hardware_before.json',h)
rclpy.init();n=rclpy.create_node(args.point+'_arrival_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();tl=TransformListener(tf,n);cv=CvBridge();colors=collections.deque(maxlen=5);depths=collections.deque(maxlen=30);infos=collections.deque(maxlen=30);native=[]
subs=[n.create_subscription(Image,'/trace/rgb/image_raw',colors.append,qos_profile_sensor_data),n.create_subscription(Image,'/trace/depth/image_raw',depths.append,QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)),n.create_subscription(CameraInfo,'/trace/rgb/camera_info',infos.append,qos_profile_sensor_data),n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',lambda x:native.__setitem__(slice(None),[x]),qos_profile_sensor_data)]
def stamp(x):return x.header.stamp.sec+x.header.stamp.nanosec*1e-9
rows=[];last=0.;last_depth=0.;end=time.monotonic()+12
try:
 while time.monotonic()<end and (args.frame_count is None or len(rows)<args.frame_count):
  rclpy.spin_once(n,timeout_sec=.02)
  if not colors or not depths or not infos:continue
  color=colors[-1];st=stamp(color)
  if st<=last:continue
  depth=min(depths,key=lambda x:abs(stamp(x)-st));info=min(infos,key=lambda x:abs(stamp(x)-st))
  age=n.get_clock().now().nanoseconds*1e-9-st
  depth_stamp=stamp(depth)
  now=st+age
  if (depth_stamp<=last_depth or abs(depth_stamp-st)>.05 or abs(stamp(info)-st)>.05
      or not 0<=age<.5 or not 0<=now-depth_stamp<.5):continue
  at=rclpy.time.Time.from_msg(color.header.stamp)
  try:
   t=tf.lookup_transform('map','base_footprint',at).transform
   if args.search_geometry:
    camera=tf.lookup_transform('map',color.header.frame_id,at).transform
  except Exception:continue
  image=cv.imgmsg_to_cv2(color,'bgr8');raw=cv.imgmsg_to_cv2(depth,'passthrough')
  name='frame_%03d'%len(rows)
  if not cv2.imwrite(str(out/(name+'.png')),image):
   raise OSError('could not write RGB image')
  np.save(out/(name+'_depth.npy'),raw)
  row={'stamp':st,'depth_stamp':depth_stamp,'camera_info_stamp':stamp(info),'rgb_depth_skew':depth_stamp-st,'age_at_capture':age,'pose_map':[t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)],'image':str(out/(name+'.png')),'depth':str(out/(name+'_depth.npy')),'rgb_frame':color.header.frame_id,'depth_frame':depth.header.frame_id,'intrinsics':list(info.k),'depth_encoding':depth.encoding,'rgb_shape':list(image.shape),'depth_shape':list(raw.shape)}
  if args.search_geometry:
   row.update(distortion=list(info.d),camera_transform_map={
    'translation':[camera.translation.x,camera.translation.y,camera.translation.z],
    'rotation_xyzw':[camera.rotation.x,camera.rotation.y,camera.rotation.z,camera.rotation.w]})
  b.save(out/(name+'.json'),row);rows.append(row);last=st;last_depth=depth_stamp
 if native and rows and rows[0]['stamp']-.05<=stamp(native[-1])<=rows[-1]['stamp']+.05:
  im=native[-1];(out/'native_camera.jpg').write_bytes(bytes(im.data));b.save(out/'native_camera.json',{'stamp':stamp(im),'format':im.format,'frame':im.header.frame_id})
finally:n.destroy_node();rclpy.try_shutdown()
h=parked();b.save(out/'hardware_after.json',h)
if len(rows)<(args.frame_count or 5):
 b.save(out/'sample_failure.json',{'reason':'insufficient_fresh_rgbd','frames':len(rows)})
 raise SystemExit(12)
poses=np.array([x['pose_map'] for x in rows]);poses[:,2]=np.unwrap(poses[:,2]);pp=np.ptp(poses,axis=0).tolist()
representative=out/'native_camera.jpg'
if not representative.is_file():
 representative=pathlib.Path(rows[len(rows)//2]['image'])
record={'point_id':args.point,'region_id':p['region'],'map_id':m['map_id'],'session_id':m['session_id'],'site_target':p['site_pose'],'goal_result':str(gp),'action_status':g.get('action_status'),'navigation_passed':bool(g.get('passed')) and not args.allow_outside_acceptance,'arrival_degraded':args.allow_outside_acceptance,'localization_mode':g['localization_mode'],'position_residual_m':math.dist(np.median(poses,axis=0)[:2],p['pose'][:2]),'yaw_residual_rad':abs(math.remainder(float(np.median(poses,axis=0)[2])-p['pose'][2],math.tau)),'settled_map_pose':np.median(poses,axis=0).tolist(),'independent_metric_error':None,'frames':len(rows),'pose_peak_to_peak':pp,'fresh_rgbd_evidence':str(out),'representative_image':str(representative),'observation_state':'UNOBSERVABLE','state_reason':'region visibility and target identity pending review of these frames','parked_disarmed_zero_motors':True,'finished_at':time.time()}
stable=pp[0]<=.02 and pp[1]<=.02 and pp[2]<=math.radians(2)
record['stationary_pose_stable']=stable;b.save(out/'visit.json',record)
if not stable:raise RuntimeError('observation pose did not settle')
p.update(last_visit=str(out/'visit.json'),last_visit_navigation_passed=record['navigation_passed'],navigation_verified=False,verification_scope='one current-epoch autonomous Nav2 arrival; repeatability and independent accuracy pending');b.save(point,p)
m.update(navigation_status=args.point+('_ARRIVAL_DEGRADED_PARKED_CAPTURED' if args.allow_outside_acceptance else '_NAV2_SUCCEEDED_PARKED_FRESH_OBSERVATION_CAPTURED'),motion_permitted=False);m['last_'+args.point+'_visit']=str(out/'visit.json');b.save(r/'manifest.json',m)
print(json.dumps(record),flush=True)
