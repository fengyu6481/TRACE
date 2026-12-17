"""Apply offline scan localization only while disarmed; preserve map/odom frame."""
import json,math,pathlib,time
import numpy as np
import baseline
from trace_autonomy.scan_matching import compose,relative
r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
proof=json.loads((r/'scan_pose_recovery.json').read_text())
if meta.get('motion_arm_attempted'):raise RuntimeError('motion occurred; new recovery required')
if proof.get('holdout_count',0)<10 or max(proof.get('pose_pp',[1]))>.02:raise RuntimeError('scan recovery not stable')
best=proof['fits'][0]['info']
if best['count']<120 or best['fraction']<.9 or best['rms']>.02:raise RuntimeError('recovery fit quality insufficient')
state=json.loads(baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if abs(time.time()-state['stamp'])>3 or state['last']['/trace/gate_state']['armed']:raise RuntimeError('vehicle not confirmed disarmed')
if any(abs(v[1])>1e-6 for v in state['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('nonzero wheel command')
if (baseline.ROOT/'data/localization_fault.json').exists():raise RuntimeError('fault requires diagnosis')
for name in ('navigation','localization','scan_sync','odom_guard','line_odometry'):baseline.end_group(name)
old=pathlib.Path(meta['recovery_from']);last=json.loads(sorted(old.glob('static_check_*.json'))[-1].read_text())
def inverse(p):
    return relative(np.asarray(p),np.zeros(3))
map_to_odom=compose(last['map_last_pose'],inverse(last['last_pose']))
recovered=np.asarray(proof['recovered_pose']);map_pose=compose(map_to_odom,recovered)
source=np.load(meta['recovery_checkpoint'],allow_pickle=False);data={k:source[k] for k in source.files};data['pose']=recovered
checkpoint=r/'relocalized_reference_checkpoint.npz';np.savez_compressed(checkpoint,**data)
map_manifest=pathlib.Path(meta['reference_manifest']);map_data=json.loads(map_manifest.read_text());map_data['final_pose']=map_pose.tolist();map_data['initialization_basis']='current scan registration against preserved references, transformed using prior observed map-to-odom; fresh AMCL validation still required';baseline.save(map_manifest,map_data)
meta.update(recovery_checkpoint=str(checkpoint),recovery_seed_pose=recovered.tolist(),origin=recovered.tolist(),relocalization_applied_at=time.time(),relocalization_scan_proof=str(r/'scan_pose_recovery.json'),relocalization_map_validated=False)
baseline.save(r/'manifest.json',meta)
baseline.end_group('tunnel')
baseline.spawn('tunnel',baseline.SSH+['-N','-o','ExitOnForwardFailure=yes','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2','-L','18765:127.0.0.1:8765','-L','18766:127.0.0.1:8766'])
baseline.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:=3.0','-p','reference_checkpoint:='+str(checkpoint)])
baseline.spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom'])
baseline.spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
baseline.localize()
print('SCAN_RECOVERY_APPLIED_DISARMED',json.dumps({'odom_pose':recovered.tolist(),'map_seed':map_pose.tolist(),'map_to_odom':map_to_odom.tolist()}))
