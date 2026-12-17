#!/usr/bin/env python3
import pathlib,subprocess,os,signal,time,json,math,yaml,numpy as np,rclpy
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');out=root/'data/offboard_runtime/recovery';d=np.load(out/'scans.npz')['ranges'];meta=json.loads((out/'metadata.json').read_text());cfg=yaml.safe_load((root/'trace_autonomy/config/icp.yaml').read_text());params=cfg['/**']['ros__parameters'];params.update({'OdomF2M/ScanMaxSize':'5000','Odom/ScanKeyFrameThr':'0.95','Icp/Iterations':'30','Icp/VoxelSize':'0.04','Odom/GuessSmoothingDelay':'0.3'});(out/'dense_icp.yaml').write_text(yaml.safe_dump(cfg));rclpy.init();n=rclpy.create_node('trace_dense_offline');clock=n.create_publisher(Clock,'/clock',10);pub=n.create_publisher(PointCloud2,'/trace/replay/input',qos_profile_sensor_data);rows=[]
def cb(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation;rows.append(dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,pose=[p.x,p.y,math.atan2(2*q.w*q.z,1-2*q.z*q.z)],valid=m.pose.covariance[0]<.25))
s=n.create_subscription(Odometry,'/trace/replay/odom',cb,qos_profile_sensor_data)
p=subprocess.Popen(['ros2','run','rtabmap_odom','icp_odometry','--ros-args','--params-file',str(out/'dense_icp.yaml'),'-p','use_sim_time:=true','-r','scan_cloud:=/trace/replay/input','-r','scan:=/unused','-r','odom:=/trace/replay/odom'],stdout=open(out/'dense_icp.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
try:
 e=time.monotonic()+15
 while pub.get_subscription_count()==0 and time.monotonic()<e:rclpy.spin_once(n,timeout_sec=.1)
 for i,rr in enumerate(d):
  m=PointCloud2();m.header.frame_id='base_footprint';m.header.stamp.sec=1000+i//10;m.header.stamp.nanosec=i%10*100000000;angles=meta['angle_min']+np.arange(len(rr))*meta['angle_increment'];good=np.isfinite(rr)&(rr>.3)&(rr<8.);pts=np.column_stack((.0959394346777203-rr[good]*np.cos(angles[good]),-.0000103974386779226-rr[good]*np.sin(angles[good]),np.full(good.sum(),.133396206697751))).astype('<f4');m.height=1;m.width=len(pts);m.fields=[PointField(name=k,offset=j*4,datatype=PointField.FLOAT32,count=1) for j,k in enumerate(('x','y','z'))];m.point_step=12;m.row_step=12*len(pts);m.is_dense=True;m.data=pts.tobytes();c=Clock();c.clock=m.header.stamp;clock.publish(c);pub.publish(m);deadline=time.monotonic()+.4;stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  while time.monotonic()<deadline:
   rclpy.spin_once(n,timeout_sec=.01)
   if rows and rows[-1]['stamp']==stamp:break
 a=np.array([v['pose'] for v in rows if v['valid']]);result=dict(input=len(d),valid=len(a),max_step=float(np.max(np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1))) if len(a)>1 else None,span=np.ptp(a,axis=0).tolist() if len(a) else None);(out/'dense_result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
finally:
 os.killpg(p.pid,signal.SIGINT);p.wait(timeout=8);n.destroy_node();rclpy.try_shutdown()
