#!/usr/bin/env python3
"""Record real acquisition CDR on the computer; never publishes control or arms."""
import argparse,pathlib,sqlite3,threading,queue,time,json,collections
import rclpy
from rclpy.serialization import serialize_message
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import LaserScan,Image,CameraInfo,CompressedImage,PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=90);p.add_argument('--root',type=pathlib.Path,default=pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/trials'));a=p.parse_args()
if a.seconds<=0 or a.seconds>600:raise ValueError('duration must be in (0,600] seconds')
a.root.mkdir(parents=True,exist_ok=True);out=a.root/time.strftime('%Y%m%d_%H%M%S');out.mkdir();pending=queue.Queue(maxsize=2048);counts=collections.Counter();drops=collections.Counter();error=[]
def writer():
 try:
  db=sqlite3.connect(out/'sensors.sqlite3');db.execute('CREATE TABLE samples(id INTEGER PRIMARY KEY,topic TEXT,type TEXT,received_ns INTEGER,stamp_ns INTEGER,cdr BLOB)');db.execute('CREATE INDEX topic_time ON samples(topic,stamp_ns)');batch=0
  while True:
   row=pending.get()
   if row is None:break
   db.execute('INSERT INTO samples(topic,type,received_ns,stamp_ns,cdr) VALUES(?,?,?,?,?)',row);batch+=1
   if batch%100==0:db.commit()
  db.commit();db.close()
 except Exception as e:error.append(str(e))
rclpy.init();n=rclpy.create_node('trace_offboard_trial_recorder');thread=threading.Thread(target=writer);thread.start()
def cb(topic,typ,m):
 stamp=0
 if hasattr(m,'header'):stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
 elif isinstance(m,Clock):stamp=m.clock.sec*1000000000+m.clock.nanosec
 try:pending.put_nowait((topic,typ,time.time_ns(),stamp,serialize_message(m)));counts[topic]+=1
 except queue.Full:drops[topic]+=1
spec=[('/scan_raw',LaserScan),('/trace/laser/points',PointCloud2),('/trace/icp/odom',Odometry),('/trace/odom_checked',Odometry),('/odom',Odometry),('/trace/nav_cmd',Twist),('/trace/cmd_requested',Twist),('/trace/gate_state',String),('/tf',TFMessage),('/tf_static',TFMessage),('/clock',Clock),('/trace/capture/rgb/compressed',CompressedImage),('/trace/rgb/camera_info',CameraInfo),('/trace/depth/image_raw',Image)]
subs=[]
for topic,t in spec:
 typ=t.__module__.split('.')[0]+'/msg/'+t.__name__;q=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL) if topic=='/tf_static' else qos_profile_sensor_data
 subs.append(n.create_subscription(t,topic,lambda m,topic=topic,typ=typ:cb(topic,typ,m),q))
start=time.monotonic();print('TRIAL_RECORDING',out,flush=True)
try:
 while time.monotonic()-start<a.seconds and not error:rclpy.spin_once(n,timeout_sec=.02)
except KeyboardInterrupt:pass
finally:
 pending.put(None);thread.join(timeout=10);report=dict(host='computer',mode='real_sensor_capture',no_control_publishers=True,elapsed=time.monotonic()-start,counts=dict(counts),dropped=dict(drops),errors=error,writer_finished=not thread.is_alive());(out/'manifest.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True);n.destroy_node();rclpy.try_shutdown()
 if error or thread.is_alive():raise RuntimeError('recording not complete')
