"""Replay RTAB-Map ICP in domain 46; no bridge, gate, or hardware publishers."""
import argparse,json,math,os,pathlib,signal,sqlite3,subprocess,time
import numpy as np,yaml,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan,PointCloud2,PointField
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import baseline
p=argparse.ArgumentParser();p.add_argument('--range',type=float,default=3.);p.add_argument('--input',choices=['scan','cloud'],default='scan');p.add_argument('--trial',default='trials/20261115_185739');a=p.parse_args()
os.environ['ROS_DOMAIN_ID']='46'
r=baseline.session();trial=r/a.trial
out=r/('mature_icp_'+('cloud_' if a.input=='cloud' else '')+'range_'+str(a.range)+('_'+trial.name if a.trial!='trials/20261115_185739' else ''));out.mkdir(exist_ok=False)
cfg=yaml.safe_load((baseline.ROOT/'trace_autonomy/config/icp_no_extrapolation.yaml').read_text())
params=cfg['/**']['ros__parameters'];params.update(use_sim_time=True,guess_frame_id='',publish_tf=False)
params['Icp/RangeMax']=str(a.range)
(out/'params.yaml').write_text(yaml.safe_dump(cfg))
con=sqlite3.connect('file:'+str(trial/'sensors.sqlite3')+'?mode=ro',uri=True)
scans=[deserialize_message(x[0],LaserScan) for x in con.execute("select cdr from samples where topic='/scan_raw' order by id")]
transforms={}
for row in con.execute("select cdr from samples where topic='/tf_static' order by id"):
 for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
con.close()
if not scans or not transforms:raise RuntimeError('missing input')
proc=subprocess.Popen(['ros2','run','rtabmap_odom','icp_odometry','--ros-args','--params-file',str(out/'params.yaml'),'-r','scan:=/replay/scan','-r','scan_cloud:=/replay/cloud','-r','odom:=/replay/odom'],stdout=open(out/'node.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();n=rclpy.create_node('isolated_mature_replay',parameter_overrides=[Parameter('use_sim_time',value=True)])
pub=n.create_publisher(LaserScan if a.input=='scan' else PointCloud2,'/replay/scan' if a.input=='scan' else '/replay/cloud',qos_profile_sensor_data);clock=n.create_publisher(Clock,'/clock',10)
static=StaticTransformBroadcaster(n);rows=[]
sub=n.create_subscription(Odometry,'/replay/odom',lambda m:rows.append({'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'pose':[m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)]}),qos_profile_sensor_data)
def pump(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.005)
try:
 static.sendTransform(list(transforms.values()));c=Clock();c.clock=scans[0].header.stamp;clock.publish(c);pump(2.)
 for m in scans:
  c.clock=m.header.stamp;clock.publish(c);pump(.003)
  if a.input=='cloud':
   # Same calibrated transform as scan_points.py, but deterministic offline conversion.
   rr=np.array(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment
   v=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(a.range,m.range_max))
   pts=np.column_stack((.0959394346777203-rr[v]*np.cos(aa[v]),-.0000103974386779226-rr[v]*np.sin(aa[v]),np.full(v.sum(),.133396206697751))).astype('<f4')
   cloud=PointCloud2();cloud.header=m.header;cloud.header.frame_id='base_footprint';cloud.height=1;cloud.width=len(pts)
   cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
   cloud.point_step=12;cloud.row_step=12*len(pts);cloud.is_dense=True;cloud.data=pts.tobytes();pub.publish(cloud)
  else:pub.publish(m)
  pump(.078)
 pump(1.)
 faults=[]
 from trace_autonomy.laser_odom_guard import motion_fault
 for x,y in zip(rows,rows[1:]):
  f=motion_fault([x['stamp']]+x['pose'],[y['stamp']]+y['pose'])
  if f:faults.append({'reason':f,'previous':x,'current':y})
 result={'candidate':'installed RTAB-Map ICP','input_type':a.input,'domain':46,'raw_input':len(scans),'output':len(rows),'max_range':a.range,'final_pose':rows[-1]['pose'] if rows else None,'faults':faults,'trial':str(trial),'no_hardware_control':True}
 baseline.save(out/'result.json',result);baseline.save(out/'poses.json',rows);print(json.dumps(result))
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 n.destroy_node();rclpy.try_shutdown()
