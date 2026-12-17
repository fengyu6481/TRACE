#!/usr/bin/env python3
"""Offline, isolated ROS domain ICP qualification. Never opens a hardware device."""
import argparse,pathlib,json,time,subprocess,os,signal,math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import LaserScan,PointCloud2,PointField
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def synthetic():
 # Independent ray casting against nonparallel, known 2D wall segments.
 segments=np.array([[[-3,-2],[5,-2]],[[5,-2],[5,5]],[[5,5],[-3,5]],[[-3,5],[-3,-2]],[[1,1],[2.5,1]],[[2.5,1],[2.5,2]],[[2.5,2],[1,2]],[[1,2],[1,1]],[[-2,1],[-.8,2.5]],[[3,-1],[4,-.5]]],float)
 angles=np.linspace(-math.pi,math.pi,720,endpoint=False)
 scans=[];truth=[]
 for index in range(151):
  # Forward then rotate, then translate on the new heading.
  if index<=50:x=.01*index;y=0.;a=0.
  elif index<=100:x=.5;y=0.;a=.006*(index-50)
  else:x=.5+.01*(index-100)*math.cos(.3);y=.01*(index-100)*math.sin(.3);a=.3
  # Sensor has the exact vendor offset and rear-facing mount.
  origin=np.array([x+.0959394*math.cos(a),y+.0959394*math.sin(a)])
  direction=np.stack((np.cos(angles+a+math.pi),np.sin(angles+a+math.pi)),axis=1)
  best=np.full(len(angles),np.inf)
  for start,end in segments:
   seg=end-start;delta=start-origin
   den=direction[:,0]*seg[1]-direction[:,1]*seg[0]
   safe=np.where(abs(den)>1e-9,den,np.nan)
   distance=(delta[0]*seg[1]-delta[1]*seg[0])/safe
   u=(delta[0]*direction[:,1]-delta[1]*direction[:,0])/safe
   good=(distance>.15)&(u>=0)&(u<=1)
   best=np.minimum(best,np.where(good,distance,np.inf))
  scans.append(best.astype(np.float32));truth.append([x,y,a])
 return scans,truth,dict(angle_min=float(angles[0]),angle_increment=float(angles[1]-angles[0]),range_min=.15,range_max=12.)
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--config',type=pathlib.Path,default=ROOT/'trace_autonomy/config/icp.yaml');parser.add_argument('--dataset',choices=['recorded','synthetic'],required=True);parser.add_argument('--cloud',action='store_true');parser.add_argument('--max-scans',type=int,default=250);args=parser.parse_args()
 if os.environ.get('ROS_DOMAIN_ID')!='47':raise RuntimeError('Use isolated ROS_DOMAIN_ID=47')
 out=ROOT/'data'/('icp_qualification_'+args.dataset+'_'+time.strftime('%Y%m%d_%H%M%S'));out.mkdir(parents=True)
 if args.dataset=='recorded':
  data=ROOT/'data/stationary_diagnostic_20261113'
  arrays=np.load(data/'scans.npz')['ranges'];timing=json.loads((data/'scan_timing.json').read_text());meta=json.loads((data/'scan_metadata.json').read_text())
  indices=np.linspace(0,len(arrays)-1,min(args.max_scans,len(arrays)),dtype=int)
  scans=[arrays[i] for i in indices];truth=None
  # Original acquisition timing is preserved in source_timing, replay uses labeled /clock.
  source_timing=[timing[i] for i in indices]
 else:scans,truth,meta=synthetic();source_timing=None
 rclpy.init();n=Node('trace_icp_offline_qualification')
 q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
 clock=n.create_publisher(Clock,'/clock',10);pub=n.create_publisher(PointCloud2 if args.cloud else LaserScan,'/trace/replay/input',q)
 static=StaticTransformBroadcaster(n)
 tf=TransformStamped();tf.header.frame_id='base_footprint';tf.child_frame_id='lidar_frame'
 tf.transform.translation.x=.0959394346777203;tf.transform.translation.y=-.0000103974386779226;tf.transform.translation.z=.133396206697751;tf.transform.rotation.z=1.
 static.sendTransform(tf)
 outputs=[];sent={};phase={}
 def receive(m):
  st=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;p=m.pose.pose.position
  row=dict(valid=all(math.isfinite(v) and 0<=v<1. for v in [m.pose.covariance[i] for i in (0,7,35)]) and abs(m.pose.pose.orientation.w*m.pose.pose.orientation.w+m.pose.pose.orientation.z*m.pose.pose.orientation.z-1)<.01,stamp=st,pose=[p.x,p.y,yaw(m.pose.pose.orientation)],covariance=list(m.pose.covariance),latency=time.monotonic()-sent[st] if st in sent else None)
  if st in phase:row['index']=phase[st]
  outputs.append(row)
 sub=n.create_subscription(Odometry,'/trace/replay/odom',receive,q)
 cmd=['ros2','run','rtabmap_odom','icp_odometry','--ros-args','--params-file',str(args.config),'-r','__node:=trace_icp_replay','-r',('scan_cloud:=/trace/replay/input' if args.cloud else 'scan:=/trace/replay/input'),'-r','odom:=/trace/replay/odom','-p','use_sim_time:=true']
 process=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(out/'icp.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
 (out/'icp_config.yaml').write_text(args.config.read_text());(out/'pid').write_text(str(process.pid));print('OUTPUT',out,flush=True)
 try:
  end=time.monotonic()+25
  while pub.get_subscription_count()==0 and time.monotonic()<end:
   if process.poll() is not None:raise RuntimeError('ICP exited '+str(process.returncode))
   rclpy.spin_once(n,timeout_sec=.1)
  if not pub.get_subscription_count():raise RuntimeError('ICP did not subscribe')
  for _ in range(15):
   c=Clock();c.clock.sec=1000;clock.publish(c);static.sendTransform(tf);rclpy.spin_once(n,timeout_sec=.1)
  for index,ranges in enumerate(scans):
   stamp=1000.+index*.2
   m=LaserScan();m.header.frame_id='lidar_frame';m.header.stamp.sec=int(stamp);m.header.stamp.nanosec=int(round((stamp-int(stamp))*1e9))
   m.angle_min=meta['angle_min'];m.angle_increment=meta['angle_increment'];m.angle_max=m.angle_min+(len(ranges)-1)*m.angle_increment;m.range_min=meta['range_min'];m.range_max=meta['range_max'];m.scan_time=.2;m.time_increment=0.
   m.ranges=np.asarray(ranges,dtype=np.float32).tolist()
   stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   c=Clock();c.clock=m.header.stamp;clock.publish(c)
   sent[stamp]=time.monotonic();phase[stamp]=index
   if args.cloud:
    angles=m.angle_min+np.arange(len(ranges))*m.angle_increment
    rr=np.asarray(ranges);good=np.isfinite(rr)&(rr>.3)&(rr<8.)
    points=np.column_stack((.0959394346777203-rr[good]*np.cos(angles[good]),-.0000103974386779226-rr[good]*np.sin(angles[good]),np.full(good.sum(),.133396206697751))).astype('<f4')
    cloud=PointCloud2();cloud.header=m.header;cloud.header.frame_id='base_footprint';cloud.height=1;cloud.width=len(points)
    cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
    cloud.point_step=12;cloud.row_step=12*len(points);cloud.is_dense=True;cloud.data=points.tobytes();pub.publish(cloud)
   else:pub.publish(m)
   deadline=time.monotonic()+1.3
   while time.monotonic()<deadline:
    rclpy.spin_once(n,timeout_sec=.01)
    if outputs and outputs[-1]['stamp']==stamp:break
   if index%50==0:print('frames',index+1,'outputs',len(outputs),flush=True)
  valid_outputs=[v for v in outputs if v['valid']]
  poses=np.array([v['pose'] for v in valid_outputs])
  result=dict(dataset=args.dataset,input_scans=len(scans),output_scans=len(outputs),valid_scans=len(valid_outputs),complete=bool(len(valid_outputs)>=.95*(len(scans)-1)),elapsed_output_latency_p95=float(np.percentile([v['latency'] for v in valid_outputs if v['latency'] is not None],95)) if valid_outputs else None)
  if len(poses):
   result.update(xy_range=np.ptp(poses[:,:2],axis=0).tolist(),yaw_range=float(np.ptp(poses[:,2])),max_translation_step=float(np.linalg.norm(np.diff(poses[:,:2],axis=0),axis=1).max()) if len(poses)>1 else 0,final_pose=poses[-1].tolist())
  if truth is not None:
   errors=[]
   for v in valid_outputs:
    if 'index' in v:errors.append(float(np.linalg.norm(np.array(v['pose'][:2])-truth[v['index']][:2])))
   result.update(max_position_error=max(errors) if errors else None,ground_truth=truth[-1])
  (out/'result.json').write_text(json.dumps(result,indent=2));print('RESULT',json.dumps(result),flush=True)
 finally:
  (out/'outputs.json').write_text(json.dumps(outputs))
  (out/'provenance.json').write_text(json.dumps(dict(mode='offline_replay',no_motor_interface=True,source_timing=source_timing,truth=truth),indent=2))
  if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=8)
  except subprocess.TimeoutExpired:process.terminate()
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
