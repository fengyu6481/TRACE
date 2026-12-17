"""Install replay-verified reference update repair without resetting the map origin."""
import argparse,json,shutil,time,pathlib
import baseline as b
p=argparse.ArgumentParser();p.add_argument('--proof',default='replay_20261116_155818_candidate');p.add_argument('--candidate',default='line_odometry_early_keyframes.py');a=p.parse_args()
r=b.session();proofdir=r/a.proof;proof=json.loads((proofdir/'result.json').read_text())
if proof['faults'] or proof['rejected']/max(1,proof['input'])>.01 or proof['published']<100 or proof.get('last_error'):raise RuntimeError('recorded motion replay discontinuous or failed')
meta=json.loads((r/'manifest.json').read_text())
health=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-health['stamp']>3 or health['last']['/trace/gate_state']['armed']:raise RuntimeError('must be freshly disarmed')
if any(abs(x[1])>1e-6 for x in health['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('wheel commands not zero')
if (b.ROOT/'data/localization_fault.json').exists():raise RuntimeError('latched localization fault requires diagnosis')
source=b.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py';shutil.copy2(source,r/('line_odometry_before_'+str(time.time_ns())+'.py'))
for name in ('scan_sync','odom_guard','line_odometry'):b.end_group(name)
shutil.copy2(r/a.candidate,source)
checkpoint=proofdir/'reference_checkpoint.npz'
b.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:=8.0','-p','reference_checkpoint:='+str(checkpoint)])
b.spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom'])
b.spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
meta['mapping_odometry_repair']=dict(at=time.time(),proof=str(proofdir/'result.json'),checkpoint=str(checkpoint),origin_reset=False)
b.save(r/'manifest.json',meta);b.record(600)
print('REPLAY_VERIFIED_REPAIR_APPLIED',proof['final_pose'],flush=True)
