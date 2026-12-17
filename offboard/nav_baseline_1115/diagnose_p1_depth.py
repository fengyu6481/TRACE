"""Read-only camera diagnosis; records raw sensor statistics while disarmed."""
import json,time
import baseline as b

script='''import json,time,collections,numpy as np,rclpy
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
rclpy.init();n=rclpy.create_node('p1_raw_depth_diagnosis');bridge=CvBridge();rows=[]
def cb(m):
 a=bridge.imgmsg_to_cv2(m,'passthrough');scale=.001 if m.encoding=='16UC1' else 1.;a=a.astype(float)*scale
 h,w=a.shape;roi=a[int(h*166/240):int(h*177/240),int(w*154/320):int(w*166/320)]
 nz=a[np.isfinite(a)&(a>0)]
 rows.append(dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,frame=m.header.frame_id,encoding=m.encoding,shape=list(a.shape),valid_fraction=float(np.mean(a>0)),nonzero_percentiles=np.percentile(nz,[0,10,50,90,100]).tolist() if len(nz) else [],target_nonzero=int(np.count_nonzero(roi)),target_pixels=int(roi.size),near_fraction=float(np.mean((a>.3)&(a<2.5)))))
s=n.create_subscription(Image,'/depth_cam/depth/image_raw',cb,qos_profile_sensor_data)
end=time.monotonic()+6
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
print(json.dumps(dict(samples=rows,nodes=n.get_node_names())));n.destroy_node();rclpy.try_shutdown()
'''
r=b.session();meta=json.loads((r/'manifest.json').read_text())
h=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json'))
if time.time()-h['stamp']>4 or h['last']['/trace/gate_state']['armed']:raise RuntimeError('fresh disarmed state required')
result=json.loads(b.remote_python(script,timeout=20))
result['parameters']=b.remote('ros2 param dump /depth_cam/camera; cat src/trace/trace_autonomy/launch/robot_offboard.launch.py',timeout=20)
result['at']=time.time();b.save(r/'p1_raw_depth_diagnosis.json',result)
print(json.dumps(result))
