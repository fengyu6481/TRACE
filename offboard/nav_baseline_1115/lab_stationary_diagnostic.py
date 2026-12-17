"""Offline scan fitting diagnostic; no ROS nodes or control."""
import json,sqlite3,math,time
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from trace_autonomy.scan_matching import LineReference,relative,compose
import baseline as b
r=b.session();db=max(r.rglob('sensors.sqlite3'),key=lambda p:p.stat().st_mtime)
con=sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True)
scans=[deserialize_message(row[0],LaserScan) for row in con.execute("select cdr from samples where topic='/scan_raw' order by id")]
odoms=[deserialize_message(row[0],Odometry) for row in con.execute("select cdr from samples where topic='/trace/line/odom' order by id")]
transforms={}
for row in con.execute("select cdr from samples where topic='/tf_static' order by id"):
 for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
con.close()
t=transforms['lidar_link'].transform;q=t.rotation
yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
sensor=transforms['lidar_frame'].transform.rotation
yaw+=math.atan2(2*(sensor.w*sensor.z+sensor.x*sensor.y),1-2*(sensor.y*sensor.y+sensor.z*sensor.z))
results={}
for maxrange in (8.,6.,4.,3.):
 poses=[];fitrows=[];ref=None;guess=np.zeros(3);errors=[]
 for m in scans[::4]:
  rr=np.asarray(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment+yaw
  good=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(maxrange,m.range_max));rr=np.where(good,rr,0.)
  points=np.column_stack((t.translation.x+rr*np.cos(aa),t.translation.y+rr*np.sin(aa)))
  try:
   if ref is None:ref=LineReference(points,good)
   pose,fit=ref.fit(points[good],guess);guess=pose;poses.append(pose);fitrows.append([fit['rms'],fit['fraction'],fit['condition']])
  except ValueError as e:errors.append(str(e))
 ar=np.array(poses);results[str(maxrange)]=dict(count=len(ar),errors=errors[:5],rejected=len(errors),
  pp=np.ptp(ar,axis=0).tolist() if len(ar) else None,last=ar[-1].tolist() if len(ar) else None,
  fit_p95=np.percentile(fitrows,95,axis=0).tolist() if fitrows else None)
p=np.array([[m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)] for m in odoms])
report=dict(stationary_only=True,hardware_control=False,input_scans=len(scans),db=str(db),
 current_odometry_pp=np.ptp(p,axis=0).tolist(),first=p[0].tolist(),last=p[-1].tolist(),fixed_first_reference=results)
b.save(r/'stationary_fit_diagnostic.json',report);print(json.dumps(report),flush=True)
