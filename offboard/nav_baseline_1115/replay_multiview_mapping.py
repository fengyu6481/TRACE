"""Offline assisted mapping of recorded A and short-motion scans, domain 46."""
import argparse,json,math,os,pathlib,signal,sqlite3,subprocess,time,uuid
import numpy as np,yaml,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry,OccupancyGrid
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer,TransformListener,TransformBroadcaster,StaticTransformBroadcaster
import baseline
p=argparse.ArgumentParser();p.add_argument('--range',type=float,default=3.);p.add_argument('--corrected-turns',action='store_true');p.add_argument('--trial',action='append');p.add_argument('--stride',type=int,default=1);p.add_argument('--odometry-only',action='store_true');p.add_argument('--rotation-coverage',action='store_true');p.add_argument('--output');a=p.parse_args()
if a.stride<1:raise ValueError('stride must be positive')
os.environ['ROS_DOMAIN_ID']='46';r=baseline.session();out=r/(a.output or ('offline_multiview_mapping'+('_range8' if a.range==8 else '')+('_turns' if a.corrected_turns else '')));out.mkdir(exist_ok=False)
transforms={};inputs=[]
source_trials=[('20261115_185303',40),('20261115_185739',None)]
if a.corrected_turns:source_trials=[('../combined_turn2',None)]
if a.trial:source_trials=[(name,None) for name in a.trial]
corrected={}
if a.corrected_turns:
 for row in json.loads((r/'replay_combined_turn2_range_3.0_candidate/poses.json').read_text()):corrected[round(row['stamp']*10**9)]=row['pose']
for name,limit in source_trials:
 con=sqlite3.connect('file:'+str(r/'trials'/name/'sensors.sqlite3')+'?mode=ro',uri=True)
 scans=[deserialize_message(x[0],LaserScan) for x in con.execute("select cdr from samples where topic='/scan_raw' order by id"+(' limit '+str(limit) if limit else ''))]
 odoms=[deserialize_message(x[0],Odometry) for x in con.execute("select cdr from samples where topic='/odom' order by id")]
 for row in con.execute("select cdr from samples where topic='/tf_static' order by id"):
  for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
 con.close();index={x.header.stamp.sec*10**9+x.header.stamp.nanosec:x for x in odoms}
 for m in scans:
  key=m.header.stamp.sec*10**9+m.header.stamp.nanosec
  if a.corrected_turns:
   near=min(corrected,key=lambda k:abs(k-key))
   if abs(near-key)<=1000:
    x,y,yaw=corrected[near];o=Odometry();o.header=m.header;o.header.frame_id='odom';o.pose.pose.position.x=x;o.pose.pose.position.y=y;o.pose.pose.orientation.z=math.sin(yaw/2);o.pose.pose.orientation.w=math.cos(yaw/2);index[key]=o
  if key in index:inputs.append((m,index[key]))
inputs=inputs[::a.stride]
cfg=yaml.safe_load((baseline.ROOT/'trace_autonomy/config/slam.yaml').read_text());cfg['slam_toolbox']['ros__parameters'].update(max_laser_range=a.range,minimum_travel_distance=.03,minimum_travel_heading=.03,do_loop_closing=False)
if a.odometry_only:
 cfg['slam_toolbox']['ros__parameters']['use_scan_matching']=False
if a.odometry_only or a.rotation_coverage:
 # Humble's outer shouldProcessScan gate checks translation only, ignoring
 # minimum_travel_heading. Zero this outer distance gate so real in-place
 # rotations reach Karto; retain time throttling and heading filtering.
 cfg['slam_toolbox']['ros__parameters']['minimum_travel_distance']=0.0
(out/'params.yaml').write_text(yaml.safe_dump(cfg))
proc=subprocess.Popen(['ros2','run','slam_toolbox','async_slam_toolbox_node','--ros-args','--params-file',str(out/'params.yaml')],stdout=open(out/'node.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();n=rclpy.create_node('isolated_multiview_mapper',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);broad=TransformBroadcaster(n);static=StaticTransformBroadcaster(n)
scan=n.create_publisher(LaserScan,'/trace/scan',qos_profile_sensor_data);clock=n.create_publisher(Clock,'/clock',10)
grids=[];sub=n.create_subscription(OccupancyGrid,'/map',lambda m:grids.append(m),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL));corrected_poses=[]
def pump(s):
 end=time.monotonic()+s
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
try:
 if not inputs:raise RuntimeError('no paired scan/odom')
 static.sendTransform(list(transforms.values()));c=Clock();c.clock=inputs[0][0].header.stamp;clock.publish(c);pump(2.)
 for m,o in inputs:
  c.clock=m.header.stamp;clock.publish(c)
  t=TransformStamped();t.header=o.header;t.header.frame_id='odom';t.child_frame_id='base_footprint';t.transform.translation.x=o.pose.pose.position.x;t.transform.translation.y=o.pose.pose.position.y;t.transform.rotation=o.pose.pose.orientation
  broad.sendTransform(t);pump(.02);scan.publish(m);pump(.08)
  try:
   ct=tf.lookup_transform('map','base_footprint',rclpy.time.Time()).transform;cq=ct.rotation
   corrected_poses.append({'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'odom':[o.pose.pose.position.x,o.pose.pose.position.y,2*math.atan2(o.pose.pose.orientation.z,o.pose.pose.orientation.w)],'map':[ct.translation.x,ct.translation.y,2*math.atan2(cq.z,cq.w)]})
  except Exception:pass
 # Extend only clock to let periodic map publication finish, without altering scans.
 for j in range(30):
  sec=inputs[-1][0].header.stamp.sec+(j+1)*.1+inputs[-1][0].header.stamp.nanosec*1e-9;c.clock.sec=int(sec);c.clock.nanosec=int((sec-int(sec))*1e9);clock.publish(c);pump(.1)
 if not grids:raise RuntimeError('no map')
 m=grids[-1];baseline.save(out/'raw_grid.json',{'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y],'data':list(m.data)})
 q=tf.lookup_transform('map','base_footprint',rclpy.time.Time()).transform;final=[q.translation.x,q.translation.y,2*math.atan2(q.rotation.z,q.rotation.w)]
 q=tf.lookup_transform('map','odom',rclpy.time.Time()).transform;map_from_odom=[q.translation.x,q.translation.y,2*math.atan2(q.rotation.z,q.rotation.w)]
 result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(out/'raw'),'--ros-args','-p','use_sim_time:=true','-p','map_subscribe_transient_local:=true'],capture_output=True,text=True,timeout=20);(out/'save.log').write_text(result.stdout+result.stderr)
 if result.returncode:raise RuntimeError('map save failed')
 info={'map_id':uuid.uuid4().hex,'input_trials':[x[0] for x in source_trials],'corrected_odometry_source':str(r/'replay_combined_turn2_range_3.0_candidate/poses.json') if a.corrected_turns else None,'paired_scans':len(inputs),'algorithm':'installed slam_toolbox occupancy mapping from measured odometry' if a.odometry_only else 'installed slam_toolbox offline assisted multiview mapping','mapping_max_range_m':a.range,'final_pose':final,'map_from_odom':map_from_odom,'raw_map_yaml':str(out/'raw.yaml'),'independent_metric_measurement':False,'no_hardware_control':True,'not_navigation_acceptance':True}
 baseline.save(out/'result.json',info);print(json.dumps(info))
 baseline.save(out/'corrected_poses.json',corrected_poses)
finally:
 os.killpg(proc.pid,signal.SIGINT)
 try:proc.wait(timeout=5)
 except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 n.destroy_node();rclpy.try_shutdown()
