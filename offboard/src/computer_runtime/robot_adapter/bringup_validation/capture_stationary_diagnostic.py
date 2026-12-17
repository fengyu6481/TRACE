#!/usr/bin/env python3
"""Stationary sensor-only capture. Does not create motor publishers/services."""
import pathlib,json,time,subprocess,os,signal,math,numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import LaserScan,Image
from nav_msgs.msg import Odometry
ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
OUT=ROOT/'data/stationary_diagnostic_20261113';OUT.mkdir(exist_ok=True)
rclpy.init();node=Node('trace_sensor_diagnostic_capture')
q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
scans=[];scan_meta=[];odometry=[];images=[];phase='warming_up';processes=[];odom_cov=None
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def on_scan(m):
 scans.append(np.array(m.ranges,dtype=np.float32));scan_meta.append([time.time(),stamp(m),phase])
 if len(scans)==1:(OUT/'scan_metadata.json').write_text(json.dumps(dict(angle_min=m.angle_min,angle_increment=m.angle_increment,range_min=m.range_min,range_max=m.range_max,frame_id=m.header.frame_id)))
def on_odom(m):
 global odom_cov
 p=m.pose.pose.position;rot=m.pose.pose.orientation
 yaw=math.atan2(2*(rot.w*rot.z+rot.x*rot.y),1-2*(rot.y*rot.y+rot.z*rot.z))
 odometry.append([time.time(),stamp(m),p.x,p.y,yaw,phase])
 if odom_cov is None:odom_cov=list(m.pose.covariance)
def on_image(raw):
 import struct
 order='<' if raw[1]&1 else '>';sec,nsec=struct.unpack_from(order+'iI',raw,4)
 images.append([time.time(),sec+nsec*1e-9,phase])
subs=[node.create_subscription(LaserScan,'/scan_raw',on_scan,q),node.create_subscription(Odometry,'/odom_rf2o',on_odom,q),node.create_subscription(Image,'/depth_cam/rgb/image_raw',on_image,q,raw=True)]
camera=None
try:
 for phase in ['laser_only','laser_and_camera','laser_camera_cpu_load']:
  if phase=='laser_and_camera':
   cmd=['ros2','launch','/home/ubuntu/ros2_ws/src/peripherals/launch/include/astra.launch.py','camera_name:=depth_cam','depth_registration:=true','enable_ir:=false','enable_point_cloud:=false','enable_colored_point_cloud:=false','tf_publish_rate:=0.0']
   camera=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(OUT/'camera.log','w'),stderr=subprocess.STDOUT,start_new_session=True);processes.append(camera)
   (OUT/'camera.pid').write_text(str(camera.pid))
  stress=[]
  if phase=='laser_camera_cpu_load':
   for _ in range(2):
    stress.append(subprocess.Popen(['python3','-c','import time; end=time.monotonic()+45\nwhile time.monotonic()<end: sum(i*i for i in range(10000))'],start_new_session=True))
   processes+=stress
  print('PHASE',phase,flush=True)
  end=time.monotonic()+45
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
  for p in stress:
   if p.poll() is None:p.terminate()
  selected=[v for v in odometry if v[-1]==phase]
  if len(selected)<20:raise RuntimeError('insufficient odometry samples in '+phase)
  if selected:
   a=np.array([v[:-1] for v in selected]);delta=np.linalg.norm(np.diff(a[:,2:4],axis=0),axis=1)
   print(json.dumps(dict(phase=phase,n=len(a),xy_range=np.ptp(a[:,2:4],axis=0).tolist(),max_step=float(delta.max()) if len(delta) else None)),flush=True)
finally:
 for p in processes:
  if p.poll() is None:
   try:os.killpg(p.pid,signal.SIGINT)
   except ProcessLookupError:pass
 for p in processes:
  try:p.wait(timeout=8)
  except subprocess.TimeoutExpired:p.terminate()
 node.destroy_node()
 if rclpy.ok():rclpy.shutdown()
 (OUT/'scan_timing.json').write_text(json.dumps(scan_meta))
 (OUT/'odometry.json').write_text(json.dumps(odometry))
 (OUT/'image_timing.json').write_text(json.dumps(images))
 (OUT/'raw_odom_covariance.json').write_text(json.dumps(odom_cov))
 if scans and all(len(v)==len(scans[0]) for v in scans):np.savez_compressed(OUT/'scans.npz',ranges=np.stack(scans))
 print('CAPTURE_SAVED',str(OUT),flush=True)
