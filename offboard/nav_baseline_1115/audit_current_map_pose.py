"""Read-only pose audit and explicit map-direction preview; never publishes control or TF."""
import datetime,json,math,pathlib,time
import numpy as np,rclpy
from rclpy.parameter import Parameter
from tf2_ros import Buffer,TransformListener
from geometry_msgs.msg import PoseWithCovarianceStamped
import cv2
import baseline as b

r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
mm=json.loads((mp/'manifest.json').read_text());grid=json.loads((mp/'raw_grid.json').read_text());g=np.asarray(grid['data']).reshape(grid['height'],grid['width'])
fit=json.loads((r/'scan_map_localization.json').read_text());point=json.loads((r/'observation_points/P1.json').read_text())
rclpy.init();n=rclpy.create_node('current_pose_readonly_audit',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);covariances=[]
sub=n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:covariances.append(m),10)
samples=[];seen=set()
def pose(t):
 q=t.rotation;return [t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
try:
 end=time.monotonic()+6
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.02)
  try:
   o=tf.lookup_transform('odom','base_footprint',rclpy.time.Time());st=o.header.stamp;k=(st.sec,st.nanosec)
   if k in seen:continue
   age=n.get_clock().now().nanoseconds*1e-9-(st.sec+st.nanosec*1e-9)
   if not 0<=age<.3:continue
   m=tf.lookup_transform('map','base_footprint',rclpy.time.Time.from_msg(st));samples.append(dict(stamp=st.sec+st.nanosec*1e-9,age=age,map=pose(m.transform),odom=pose(o.transform)));seen.add(k)
  except Exception:continue
 publishers=[x.node_name for x in n.get_publishers_info_by_topic('/tf')]
finally:n.destroy_node();rclpy.try_shutdown()
if len(samples)<20:raise RuntimeError('insufficient fresh transforms')
ar=np.array([x['map'] for x in samples]);ar[:,2]=np.unwrap(ar[:,2]);med=np.median(ar,axis=0);live=np.array(samples[-1]['map']);odom=np.array(samples[-1]['odom'])
anchor=np.array(mm['map_from_odom']);c,s=np.cos(anchor[2]),np.sin(anchor[2]);rot=np.array([[c,s],[-s,c]])
poly=np.array(mm['allowed_polygon'])@rot+anchor[:2]
in_old=(live[:2]-anchor[:2])@rot.T
relative=math.atan2(math.sin(live[2]-anchor[2]),math.cos(live[2]-anchor[2]))
xs=np.array(mm['allowed_polygon'])[:,0];ys=np.array(mm['allowed_polygon'])[:,1]
dist=dict(back=float(in_old[0]-xs.min()),front=float(xs.max()-in_old[0]),left=float(ys.max()-in_old[1]),right=float(in_old[1]-ys.min()))
query="import json,pathlib,time;h=json.loads(pathlib.Path("+repr(meta['robot_runtime']+'/robot_health.json')+").read_text());print(json.dumps(dict(now=time.time(),health=h)))"
start=time.monotonic();state=json.loads(b.remote_python(query));request_seconds=time.monotonic()-start;h=state['health'];last=h['last']
gate=last['/trace/gate_state'];motors=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
fresh=request_seconds<8 and 0<=state['now']-h['stamp']<4 and all(0<=h['stamp']-v['time']<2 for v in (gate,motors,cmd))
parked=fresh and gate['armed'] is False and len(motors['motor_rps'])==4 and all(abs(x[1])<1e-9 for x in motors['motor_rps']) and all(abs(cmd[k])<1e-9 for k in ('linear_x','linear_y','angular_z'))
report=dict(at=time.time(),map_id=meta['map_id'],current_map_pose=live.tolist(),median_map_pose=med.tolist(),current_new_odom_pose=odom.tolist(),map_heading_deg=math.degrees(live[2]),
 map_axes='x right, y up on north-up-free saved map image; no geographic north claim',fresh_pose_samples=len(samples),sample_pose_peak_to_peak=np.ptp(ar,axis=0).tolist(),latest_transform_age_s=samples[-1]['age'],tf_publishers=publishers,
 P1_registered_pose=point['pose'],P1_position_difference_m=float(np.linalg.norm(live[:2]-np.array(point['pose'][:2]))),P1_heading_difference_deg=math.degrees(live[2]-point['pose'][2]),
 fresh_scan_fit=dict(at=fit['at'],pose=fit['pose'],passed=fit['passed'],selected_range_m=fit['range_m'],position_difference_from_live_m=float(np.linalg.norm(live[:2]-np.array(fit['pose'][:2]))),heading_difference_from_live_deg=math.degrees(live[2]-fit['pose'][2]),range_results={k:{kk:v for kk,v in d.items() if kk not in ('holdout','optimizer_candidates')} for k,d in fit['results'].items()}),
 nominal_tilted_polygon_map=poly.tolist(),tilted_long_axis_heading_deg=math.degrees(anchor[2]),heading_relative_to_tilted_long_axis_deg=math.degrees(relative),
 position_in_old_final_transformed_region_frame=in_old.tolist(),nominal_center_to_edges_m=dist,nominal_distances_independently_measured=False,
 motion_permitted=False,current_disarmed_zero_commands_verified=parked,battery_mv=last.get('/ros_robot_controller/battery',{}).get('millivolts'),
 interpretation='near P1 and original mapping start corner; close to the back/left edges of accepted tilted polygon; nose toward its long-side interior',
 uncertainty='local prior-assisted laser fit and live AMCL, not independent physical survey or global relocalization; final old-frame polygon is nominal, not recovered historic physical boundary')
if covariances:
 report['amcl_last_covariance_diagonal']=np.diag(np.array(covariances[-1].pose.covariance).reshape(6,6)).tolist()
b.save(r/'current_map_pose_audit.json',report)
# Explicit picture: map axes and live pose only, no historic trajectory overlay.
res=grid['resolution'];origin=np.array(grid['origin']);scale=5
im=np.full((*g.shape,3),205,np.uint8);im[(g>=0)&(g<=25)]=250;im[g>=65]=25
im=cv2.flip(cv2.resize(im,None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST),0)
def pixel(xy):return int(round((xy[0]-origin[0])/res*scale)),im.shape[0]-1-int(round((xy[1]-origin[1])/res*scale))
cv2.polylines(im,[np.array([pixel(v) for v in poly],np.int32)],True,(220,110,20),3)
pos=pixel(live[:2]);end=pixel(live[:2]+.65*np.array([np.cos(live[2]),np.sin(live[2])]))
cv2.circle(im,pos,7,(0,150,70),-1);cv2.arrowedLine(im,pos,end,(0,150,70),5,tipLength=.2)
cv2.putText(im,'ROBOT / near P1',(pos[0]-70,pos[1]-25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,110,50),2)
cv2.putText(im,'NOSE',(end[0]+5,end[1]),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,110,50),2)
rightvec=np.array([np.sin(live[2]),-np.cos(live[2])]);rightend=pixel(live[:2]+.7*rightvec)
cv2.arrowedLine(im,pos,rightend,(0,140,240),3,tipLength=.2);cv2.putText(im,'robot RIGHT / interior',(rightend[0],rightend[1]+22),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,110,200),1)
cv2.putText(im,'Blue: accepted nominal tilted activity area',(15,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(180,90,0),2)
canvas=np.full((max(im.shape[0],870),im.shape[1]+510,3),255,np.uint8);canvas[:im.shape[0],:im.shape[1]]=im
x=im.shape[1]+20;y=35
texts=['CURRENT ROBOT POSE AUDIT','Near top-left / P1 corner','Nose: image right, slightly down','Toward long-side interior','',f'map x = {live[0]:.3f} m',f'map y = {live[1]:.3f} m',f'map yaw = {math.degrees(live[2]):.1f} deg','Map +x: right; +y: up','No geographic north assumption','',f'Difference from P1: {report["P1_position_difference_m"]*100:.1f} cm',f'Laser-fit difference: {report["fresh_scan_fit"]["position_difference_from_live_m"]*100:.1f} cm','Differences between estimates,','not independently measured accuracy','','Nominal center-to-blue-edge:',f'Back {dist["back"]:.2f} m; left {dist["left"]:.2f} m',f'Front {dist["front"]:.2f} m; right {dist["right"]:.2f} m','Computed from the tilted frame;','not tape-measured boundaries','','DISARMED / NO MOTION', 'P1B has not been registered']
for text in texts:cv2.putText(canvas,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,.55,(35,35,35),1,cv2.LINE_AA);y+=31
cv2.imwrite(str(r/'current_map_pose_audit.png'),canvas)
print(json.dumps({k:v for k,v in report.items() if k not in ('fresh_scan_fit','tf_publishers')}));print('PREVIEW',r/'current_map_pose_audit.png')