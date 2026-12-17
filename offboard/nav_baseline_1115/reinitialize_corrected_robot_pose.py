"""Archive the diagnosed pre-repair robot pose fault after measured pose recovery."""
import json
import baseline as b
meta=json.loads((b.session()/'manifest.json').read_text())
code='''import json,pathlib,time,math,rclpy,numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');r=pathlib.Path(__RUNTIME_PATH__)
fault=root/'data/localization_fault.json';evidence=json.loads(fault.read_text())
if evidence['reason']!='odometry_translation_jump' or evidence['current'][0]>=__REPAIR_TIME__:raise RuntimeError('fault does not match pre-repair event')
health=json.loads((r/'robot_health.json').read_text())
if time.time()-health['stamp']>3 or health['last']['/trace/gate_state']['armed'] or any(abs(x[1])>1e-6 for x in health['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('must remain stationary/disarmed')
rclpy.init();n=rclpy.create_node('verify_corrected_offboard_pose');rows=[]
def cb(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation;stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 if abs(time.time()-stamp)<.5:rows.append([stamp,p.x,p.y,2*math.atan2(q.z,q.w)])
sub=n.create_subscription(Odometry,'/trace/offboard/odom',cb,qos_profile_sensor_data);end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
n.destroy_node();rclpy.try_shutdown()
if len(rows)<20 or np.ptp(np.asarray(rows)[:,1:],axis=0).max()>.02:raise RuntimeError('corrected pose not stable/fresh')
last=rows[-1]
if not -.1<last[1]<.5 or not .25<last[2]<.7:raise RuntimeError('corrected pose outside diagnosed envelope')
proof=dict(at=time.time(),reason='old scan reference translation jump; current scan-to-map repair applied and fresh offboard pose verified',fault=evidence,corrected_samples=rows)
(r/'pose_reinitialization_proof.json').write_text(json.dumps(proof,indent=2));fault.rename(r/'localization_fault_before_scan_pose_repair.json')
print(json.dumps(dict(corrected_pose=last,old_fault_archived=True)))
'''.replace('__RUNTIME_PATH__',repr(meta['robot_runtime'])).replace('__REPAIR_TIME__',repr(meta['relocalization_applied_at']))
result=b.remote_python(code,timeout=20);b.save(b.session()/'robot_pose_reinitialization.json',dict(response=result,reason='old fault archived only after matched scan pose repair and stable fresh input'));print(result,flush=True)
