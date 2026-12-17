#!/usr/bin/env python3
import json,time,pathlib,math,collections,numpy as np,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import LaserScan,Image,CameraInfo
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from trace_autonomy.planning import reachable,frontier_candidates,observation_candidates,yaw
from trace_autonomy.perception import detect_blocks
from cv_bridge import CvBridge
rclpy.init();n=rclpy.create_node('trace_offboard_live_check',parameter_overrides=[Parameter('use_sim_time',value=True)]);tf=Buffer();tl=TransformListener(tf,n);samples=collections.defaultdict(list);latest={};poses=[]
def cb(k,m):
 latest[k]=m
 if hasattr(m,'header'):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;now=n.get_clock().now().nanoseconds*1e-9
  samples[k].append(now-stamp)
 if k=='odom':
  p=m.pose.pose.position;poses.append([p.x,p.y,yaw(m.pose.pose.orientation)])
subs=[]
for k,t,topic in [('scan',LaserScan,'/scan_raw'),('rgb',Image,'/trace/rgb/image_raw'),('depth',Image,'/trace/depth/image_raw'),('info',CameraInfo,'/trace/rgb/camera_info'),('odom',Odometry,'/odom'),('gate',String,'/trace/gate_state')]:subs.append(n.create_subscription(t,topic,lambda m,k=k:cb(k,m),qos_profile_sensor_data))
subs.append(n.create_subscription(OccupancyGrid,'/trace/bounded_map',lambda m:cb('map',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
start=time.monotonic()
while time.monotonic()-start<15:rclpy.spin_once(n,timeout_sec=.02)
result={'duration':time.monotonic()-start,'sensors':{k:dict(count=len(v),age_p50=float(np.percentile(v,50)),age_p95=float(np.percentile(v,95)),max_age=float(max(v))) for k,v in samples.items() if v},'pose_samples':len(poses)}
if poses:
 a=np.array(poses);result['pose_first']=poses[0];result['pose_last']=poses[-1];result['stationary_translation_span']=float(np.max(np.linalg.norm(a[:,:2]-a[0,:2],axis=1)));result['stationary_yaw_span']=float(np.max(np.abs(np.arctan2(np.sin(a[:,2]-a[0,2]),np.cos(a[:,2]-a[0,2])))))
try:
 t=tf.lookup_transform('map','base_footprint',rclpy.time.Time());p=(t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation));m=latest['map'];g,free,dist=reachable(m,p)
 result['map']=dict(pose=p,size=[m.info.width,m.info.height],reachable=int(np.isfinite(dist).sum()),frontiers=frontier_candidates(m,p,[]),observations=len(observation_candidates(m,p)),free=int((g==0).sum()))
 rgb=latest['rgb'];dep=latest['depth'];info=latest['info'];t=tf.lookup_transform('map',rgb.header.frame_id,rclpy.time.Time.from_msg(rgb.header.stamp));b=CvBridge();depth=b.imgmsg_to_cv2(dep,'passthrough').astype(np.float32)*(.001 if dep.encoding=='16UC1' else 1.)
 result['camera']=dict(frame=rgb.header.frame_id,depth_frame=dep.header.frame_id,info_frame=info.header.frame_id,skew=(rgb.header.stamp.sec-dep.header.stamp.sec)+(rgb.header.stamp.nanosec-dep.header.stamp.nanosec)*1e-9,detected=detect_blocks(b.imgmsg_to_cv2(rgb,'bgr8'),depth,info,t))
except Exception as e:result['validation_error']=str(e)
if 'gate' in latest:result['gate']=json.loads(latest['gate'].data)
r=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/offboard_runtime');(r/'stationary_live.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True);n.destroy_node();rclpy.try_shutdown()
