"""Apply a bounded, measured scan correction while preserving checked odometry."""
import json, math, time, pathlib, runpy
import numpy as np, rclpy
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from trace_autonomy.scan_matching import compose, relative
import baseline as b

r=b.session();meta=json.loads((r/'manifest.json').read_text())
evidence=sorted(r.glob('stationary_scan_fit_*/result.json'))[-1]
proof=json.loads(evidence.read_text());near,full=proof['results']
def angle(x):return math.atan2(math.sin(x),math.cos(x))
if time.time()-proof['at']>180:raise RuntimeError('scan evidence stale')
if near['fraction_within10cm']<.95 or near['p50']>.03 or near['rays']<80:raise RuntimeError('near scan fit unqualified')
if math.dist(near['pose'][:2],full['pose'][:2])>.08 or abs(angle(near['pose'][2]-full['pose'][2]))>.05:raise RuntimeError('range fits disagree')
old=np.array(proof['observed_poses']['map']);measured=np.array(near['pose'])
if np.linalg.norm(old[:2]-measured[:2])>.35 or abs(angle(old[2]-measured[2]))>.25:raise RuntimeError('correction outside local bound')
for value,bound in zip(measured,proof['search_bounds']):
    if min(value-bound[0],bound[1]-value)<.015:raise RuntimeError('fit at search boundary')
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-state['stamp']>3 or state['last']['/trace/gate_state']['armed'] or any(abs(v[1])>1e-6 for v in state['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('must remain stationary/disarmed')
rclpy.init();n=rclpy.create_node('trace_stationary_anchor_correction',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n)
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
t=tf.lookup_transform('odom','base_footprint',rclpy.time.Time()).transform
odom=np.array([t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)])
n.destroy_node();rclpy.try_shutdown()
observed=np.array(proof['observed_poses']['odom'])
if np.linalg.norm(odom[:2]-observed[:2])>.02 or abs(angle(odom[2]-observed[2]))>.03:raise RuntimeError('robot pose changed since measurement')
anchor=compose(measured,relative(odom,np.zeros(3)))
b.save(evidence.parent/'manifest_before.json',meta)
meta.update(map_to_original_odom=anchor.tolist(),relocalization_applied_at=time.time(),current_scan_pose=near['pose'],coordinate_repair_evidence=str(evidence),relocalization_map_validated=False)
b.save(r/'manifest.json',meta)
runpy.run_path(str(b.TOOLS/'use_local_observation_anchor.py'),run_name='__main__')
b.save(evidence.parent/'applied.json',dict(at=time.time(),measured_pose=near['pose'],odom=odom.tolist(),old_map_pose=old.tolist(),anchor=anchor.tolist(),motor_commands_unchanged=True,scope='session only'))
print('STATIONARY_SCAN_CORRECTION_APPLIED',json.dumps(dict(measured_pose=near['pose'],anchor=anchor.tolist())),flush=True)
