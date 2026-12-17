"""Stationary native sensor comparison; disarms and always restores depth projector."""
import json,time
import baseline
stop=baseline.service_stop()
if not stop.get('success'):raise RuntimeError('cannot acknowledge disarm')
code='''import json,time,pathlib,numpy as np,rclpy
from std_srvs.srv import SetBool
from sensor_msgs.msg import LaserScan,Image
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
rclpy.init();n=rclpy.create_node('baseline_stationary_projector_comparison')
c=n.create_client(SetBool,'/depth_cam/set_laser_enable')
if not c.wait_for_service(timeout_sec=4):raise RuntimeError('projector service missing')
scans=[];depth=[]
n.create_subscription(LaserScan,'/scan_raw',lambda m:scans.append(m),qos_profile_sensor_data)
n.create_subscription(Image,'/depth_cam/depth/image_raw',lambda m:depth.append(m),QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE))
def pump(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def laser(value):
 f=c.call_async(SetBool.Request(data=value));end=time.monotonic()+4
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
 if not f.done():raise RuntimeError('projector timeout')
 r=f.result();return dict(success=r.success,message=r.message)
out={'no_chassis_commands':True,'off_is_diagnostic_only':True,'phases':{}}
try:
 for label,value in [('on_before',True),('off',False),('on_after',True)]:
  ack=laser(value);pump(1);scans.clear();depth.clear();pump(6)
  rr=np.array([m.ranges for m in scans]);valid=np.isfinite(rr)&(rr>=.3)&(rr<=8)
  med=np.nanmedian(np.where(valid,rr,np.nan),axis=0)
  d=depth[-1] if depth else None
  out['phases'][label]={'ack':ack,'scans':len(scans),'median_ranges':[float(x) if np.isfinite(x) else None for x in med],
   'valid_fraction':valid.mean(axis=0).tolist(),'depth_count':len(depth),'depth_valid_fraction':float((np.frombuffer(d.data,dtype='<u2')>0).mean()) if d else None}
finally:
 out['restore']=laser(True)
 print(json.dumps(out),flush=True);n.destroy_node();rclpy.try_shutdown()
'''
x=json.loads(baseline.remote_python(code,timeout=45));baseline.save(baseline.session()/('projector_comparison_'+str(time.time_ns())+'.json'),x)
import numpy as np
ph=x['phases'];a=np.array([float('nan') if v is None else v for v in ph['on_before']['median_ranges']]);b=np.array([float('nan') if v is None else v for v in ph['off']['median_ranges']]);c=np.array([float('nan') if v is None else v for v in ph['on_after']['median_ranges']])
good=np.isfinite(a)&np.isfinite(b)&np.isfinite(c)
print(json.dumps({'phases':{k:{i:v for i,v in d.items() if i not in ['median_ranges','valid_fraction']} for k,d in ph.items()},
 'restore':x['restore'],'comparable_rays':int(good.sum()),'off_change_p50_p95':np.percentile(np.abs(b[good]-a[good]),[50,95]).tolist(),
 'on_return_change_p50_p95':np.percentile(np.abs(c[good]-a[good]),[50,95]).tolist()}),flush=True)
