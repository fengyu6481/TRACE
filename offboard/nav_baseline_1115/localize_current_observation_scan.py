"""Estimate current scan-to-map pose while the chassis remains disarmed."""
import json,math,pathlib,time
import numpy as np,rclpy
from scipy.spatial import cKDTree
from scipy.optimize import differential_evolution,least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-state['stamp']>3 or state['last']['/trace/gate_state']['armed'] or any(abs(v[1])>1e-6 for v in state['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('must be stationary and disarmed')
out=r/('stationary_scan_fit_'+time.strftime('%H%M%S'));out.mkdir()
rclpy.init();n=rclpy.create_node('observation_scan_localization',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);scans=[];sub=n.create_subscription(LaserScan,'/scan_raw',scans.append,qos_profile_sensor_data)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
m=scans[-1];t=tf.lookup_transform('base_footprint',m.header.frame_id,rclpy.time.Time()).transform;q=t.rotation
rot=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();tr=np.array([t.translation.x,t.translation.y,t.translation.z])
rr=np.array(m.ranges);angles=m.angle_min+np.arange(len(rr))*m.angle_increment
raw=np.c_[rr*np.cos(angles),rr*np.sin(angles),np.zeros(len(rr))]
points=(raw@rot.T+tr)[:,:2];valid=np.isfinite(rr)&(rr>.3)&(rr<8.)
poses={}
for frame in ('map','odom'):
 t=tf.lookup_transform(frame,'base_footprint',rclpy.time.Time()).transform
 poses[frame]=[t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)]
np.savez_compressed(out/'scan.npz',points=points,range=rr,valid=valid,stamp=np.array([m.header.stamp.sec+m.header.stamp.nanosec*1e-9]))
n.destroy_node();rclpy.try_shutdown()
g=json.loads((mp/'raw_grid.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width']);yy,xx=np.where(ar>=65)
tree=cKDTree(np.c_[g['origin'][0]+(xx+.5)*g['resolution'],g['origin'][1]+(yy+.5)*g['resolution']])
def world(p,pose):
 c,s=math.cos(pose[2]),math.sin(pose[2]);return p@np.array([[c,s],[-s,c]])+pose[:2]
results=[]
for max_range in (3.,8.):
 p=points[valid&(rr<=max_range)][::2]
 def score(pose):
  d=tree.query(world(p,pose))[0]
  return float(np.mean(np.minimum(d,.20)**2))
 center=poses['map'];bounds=[(center[0]-.4,center[0]+.4),(center[1]-.4,center[1]+.4),(center[2]-.35,center[2]+.35)]
 fit=differential_evolution(score,bounds,popsize=15,maxiter=75,tol=1e-7,seed=42,polish=True)
 allp=points[valid&(rr<=max_range)];dist=tree.query(world(allp,fit.x))[0]
 results.append(dict(range=max_range,pose=fit.x.tolist(),score=fit.fun,p50=float(np.median(dist)),p95=float(np.percentile(dist,95)),fraction_within10cm=float(np.mean(dist<=.1)),rays=len(allp)))
report=dict(at=time.time(),observed_poses=poses,search_bounds=bounds,results=results,
    chassis_disarmed=True,no_motion_or_pose_applied=True,no_independent_pose_truth=True)
b.save(out/'result.json',report);print(json.dumps(report),flush=True);print('EVIDENCE',out,flush=True)
