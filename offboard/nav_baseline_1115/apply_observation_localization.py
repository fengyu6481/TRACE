"""Apply measured local scan pose while disarmed, retaining original region frame."""
import json,math,pathlib,time,yaml
import numpy as np
from trace_autonomy.scan_matching import compose,relative
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());proof=json.loads((r/'scan_map_pose_diagnosis.json').read_text())
fit=proof['results'][0]
if time.time()-proof['at']>180 or fit['fraction_within10cm']<.90 or fit['p50']>.04:raise RuntimeError('current measured scan pose unqualified')
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-state['stamp']>3 or state['last']['/trace/gate_state']['armed'] or any(abs(x[1])>1e-6 for x in state['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('not confirmed stationary/disarmed')
mapping=pathlib.Path(meta['recovery_from']);last_odom=np.array(json.loads((mapping/'replay_20261116_160810/result.json').read_text())['final_pose'])
mapmeta=json.loads(pathlib.Path(meta['reference_manifest']).read_text());last_map=np.array(mapmeta['final_pose'])
map_to_original_odom=compose(last_map,relative(last_odom,np.zeros(3)))
target_odom=relative(map_to_original_odom,np.array(fit['pose']))
line=np.array(json.loads((r/'line_odometry_health.json').read_text())['pose'])
anchor=compose(target_odom,relative(line,np.zeros(3)))
for name in ('navigation','localization','scan_sync','odom_guard'):b.end_group(name)
rr=meta['robot_runtime']
code='''import pathlib,json,time,signal,os,subprocess
r=pathlib.Path(__RUNTIME_PATH__);owners=[]
for path in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
 try:
  args=path.read_bytes().split(b'\\0')
  if len(args)>1 and args[1]==b'/home/ubuntu/ros2_ws/install/trace_autonomy/lib/trace_autonomy/laser_odom_guard':owners.append(int(path.parent.name))
 except (FileNotFoundError,PermissionError):pass
if len(owners)!=1:raise RuntimeError('expected one checked odometry owner')
os.kill(owners[0],signal.SIGINT);end=time.monotonic()+4
while pathlib.Path('/proc/'+str(owners[0])).exists() and time.monotonic()<end:time.sleep(.05)
if pathlib.Path('/proc/'+str(owners[0])).exists():raise RuntimeError('old guard did not exit')
env=os.environ.copy();env['TRACE_RUNTIME_DIR']=str(r)
p=subprocess.Popen(['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','input_topic:=/trace/offboard/odom'],stdin=subprocess.DEVNULL,stdout=open(r/'robot_odom_guard.log','a'),stderr=subprocess.STDOUT,start_new_session=True,env=env)
(r/'robot_odom_guard.process.json').write_text(json.dumps(dict(pid=p.pid,cmd=['ros2','run','trace_autonomy','laser_odom_guard'])))
print('ROBOT_ODOMETRY_GUARD_RESTARTED_DISARMED')
'''.replace('__RUNTIME_PATH__',repr(rr))
print(b.remote_python(code,timeout=20),flush=True)
b.spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom',
 '-p','origin_x:='+str(anchor[0]),'-p','origin_y:='+str(anchor[1]),'-p','origin_yaw:='+str(anchor[2])])
b.spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
path=r/'observation_nav2.yaml';cfg=yaml.safe_load(path.read_text());params=cfg['amcl']['ros__parameters']
params.update(laser_max_range=3.,initial_pose=dict(zip(('x','y','yaw'),fit['pose'])),initial_cov_xx=.0025,initial_cov_yy=.0025,initial_cov_aa=.007615)
path.write_text(yaml.safe_dump(cfg,sort_keys=False));b.spawn('localization',['ros2','launch',str(r/'observation_localization.launch.py')])
b.spawn('navigation',['ros2','launch','trace_autonomy','navigation.launch.py'])
meta.update(relocalization_applied_at=time.time(),relocalization_map_validated=False,
 current_scan_pose=fit['pose'],guard_anchor=anchor.tolist(),map_to_original_odom=map_to_original_odom.tolist(),
 coordinate_repair_evidence=str(r/'scan_map_pose_diagnosis.json'))
b.save(r/'manifest.json',meta)
print('LOCAL_SCAN_POSE_APPLIED_DISARMED',json.dumps(dict(map_pose=fit['pose'],original_odom_pose=target_odom.tolist(),anchor=anchor.tolist())),flush=True)
