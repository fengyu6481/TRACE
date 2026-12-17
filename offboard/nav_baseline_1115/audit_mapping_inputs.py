import json,math,sqlite3,collections
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import baseline as b
for name in ('20261120_163846','20261120_165835'):
 c=sqlite3.connect('file:'+str(b.session()/'trials'/name/'sensors.sqlite3')+'?mode=ro',uri=True)
 scans=[deserialize_message(x[0],LaserScan) for x in c.execute("select cdr from samples where topic='/scan_raw' order by id")]
 od=[deserialize_message(x[0],Odometry) for x in c.execute("select cdr from samples where topic='/odom' order by id")]
 idx={o.header.stamp.sec*10**9+o.header.stamp.nanosec:o for o in od};yaw=[]
 for s in scans:
  key=s.header.stamp.sec*10**9+s.header.stamp.nanosec
  if key in idx:
   q=idx[key].pose.pose.orientation;yaw.append(2*math.atan2(q.z,q.w))
 print(json.dumps({'trial':name,'scans':len(scans),'odom':len(od),'paired':len(yaw),'yaw_min_max':[min(yaw),max(yaw)],'yaw_bins':dict(collections.Counter(round(y,1) for y in yaw))}))
