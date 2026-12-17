import pathlib,json,sqlite3,numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import baseline
r=baseline.session();trial=sorted((r/'trials').glob('*/sensors.sqlite3'))[-1]
con=sqlite3.connect('file:'+str(trial)+'?mode=ro',uri=True)
rows=[]
for stamp,blob in con.execute("select stamp_ns,cdr from samples where topic='/trace/line/odom' order by id"):
 m=deserialize_message(blob,Odometry);p=m.pose.pose.position;q=m.pose.pose.orientation
 rows.append([stamp*1e-9,p.x,p.y,2*np.arctan2(q.z,q.w)])
scans=[]
for stamp,blob in con.execute("select stamp_ns,cdr from samples where topic='/scan_raw' order by id limit 30"):
 m=deserialize_message(blob,LaserScan);scans.append({'stamp':stamp*1e-9,'rays':len(m.ranges),'angle_increment':m.angle_increment,'scan_time':m.scan_time})
con.close();out={'trial':str(trial),'frames':len(rows),'first_scans':scans,'windows':[]}
if rows:
 a=np.array(rows);a[:,3]=np.unwrap(a[:,3]);start=a[0,0]
 for offset in np.arange(0,a[-1,0]-start,10):
  p=a[(a[:,0]>=start+offset)&(a[:,0]<start+offset+10)]
  if len(p):out['windows'].append({'offset':float(offset),'count':len(p),'pp':np.ptp(p[:,1:],axis=0).tolist(),'first':p[0,1:].tolist(),'last':p[-1,1:].tolist()})
baseline.save(r/'static_drift_diagnostic.json',out)
print(json.dumps({k:v for k,v in out.items() if k!='first_scans'}))
