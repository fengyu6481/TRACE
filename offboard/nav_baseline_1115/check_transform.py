import json,time,math
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
from scipy.spatial import cKDTree
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=baseline.pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width']);yy,xx=np.where(ar>=65)
tree=cKDTree(np.column_stack((g['origin'][0]+(xx+.5)*g['resolution'],g['origin'][1]+(yy+.5)*g['resolution'])))
rclpy.init();n=rclpy.create_node('baseline_transform_diagnostic',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer(node=n);listener=TransformListener(tf,n);scans=[];n.create_subscription(LaserScan,'/scan_raw',lambda m:scans.append(m),qos_profile_sensor_data)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
m=scans[-1];a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment;rr=np.array(m.ranges);v=np.isfinite(rr)&(rr>.3)&(rr<8.)
raw=np.column_stack((rr[v]*np.cos(a[v]),rr[v]*np.sin(a[v])))
out={'scan':{'angle_min':m.angle_min,'angle_max':m.angle_max,'increment':m.angle_increment,'rays':len(rr),'frame':m.header.frame_id},'transforms':{}}
for target in ['base_footprint','odom','map']:
 t=tf.lookup_transform(target,m.header.frame_id,rclpy.time.Time()).transform;q=t.rotation
 rot=np.array([[1-2*q.y*q.y-2*q.z*q.z,2*q.x*q.y-2*q.z*q.w],[2*q.x*q.y+2*q.z*q.w,1-2*q.x*q.x-2*q.z*q.z]])
 pts=raw@rot.T+np.array([t.translation.x,t.translation.y]);theta=2*math.atan2(q.z,q.w)
 item={'translation':[t.translation.x,t.translation.y,t.translation.z],'quaternion':[q.x,q.y,q.z,q.w],'rotation_xy':rot.tolist(),'simple_yaw':theta}
 if target=='map':
  d=tree.query(pts)[0];item['full_rotation_match']={'within_10cm':float((d<.1).mean()),'p95':float(np.percentile(d,95))}
  c,s=math.cos(theta),math.sin(theta);p=raw@np.array([[c,-s],[s,c]]).T+np.array([t.translation.x,t.translation.y]);d=tree.query(p)[0]
  item['simple_yaw_match']={'within_10cm':float((d<.1).mean()),'p95':float(np.percentile(d,95))}
  np.savez(r/'stopped_global_scan.npz',points=pts,raw=raw)
 out['transforms'][target]=item
baseline.save(r/('transform_diagnostic_'+str(time.time_ns())+'.json'),out);print(json.dumps(out))
n.destroy_node();rclpy.try_shutdown()
