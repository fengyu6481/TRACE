"""Persist a qualified, stationary project start pose in the active saved map."""
import json,math,time
import baseline as b

r=b.session();meta=json.loads((r/'manifest.json').read_text())
proof_path=r/'scan_map_localization.json'
if not proof_path.exists():raise RuntimeError('fresh scan/map localization evidence is required')
proof=json.loads(proof_path.read_text())
if proof.get('map_id')!=meta.get('map_id') or not proof.get('passed'):
 raise RuntimeError('scan/map localization did not qualify for the active map')
if proof.get('session_id')!=meta.get('session_id'):
 raise RuntimeError('scan/map localization belongs to another session')
if time.time()-proof.get('at',0)>180:raise RuntimeError('scan/map localization evidence is stale')
fit=proof.get('results',{}).get(str(proof.get('range_m')),{})
pp=fit.get('holdout_pose_pp',[])
if len(pp)!=3 or pp[2]>.05:
 raise RuntimeError('scan/map holdout stability did not qualify')
if fit.get('fraction_within10cm',0)<.9 or fit.get('p50',1)>.04 or fit.get('rays',0)<120:
 raise RuntimeError('scan/map geometry did not qualify')
registry=json.loads((b.BASE.parent/'current_map.json').read_text())
if registry.get('map_id')!=meta.get('map_id'):
 raise RuntimeError('active map and current map registry disagree')
query="import json,pathlib,time; print(json.dumps([time.time(),json.loads(pathlib.Path("+repr(meta['robot_runtime']+'/robot_health.json')+").read_text())]))"
robot_now,health=json.loads(b.remote_python(query))
last=health.get('last',{});gate=last.get('/trace/gate_state',{});motors=last.get('/ros_robot_controller/set_motor',{});cmd=last.get('/trace/driver_cmd',{})
fresh=0<=robot_now-health.get('stamp',0)<4 and all(0<=robot_now-v.get('time',0)<2 for v in (gate,motors,cmd))
parked=fresh and gate.get('armed') is False and len(motors.get('motor_rps',[]))==4
parked=parked and all(abs(v[1])<1e-9 for v in motors['motor_rps'])
parked=parked and all(abs(cmd.get(k,1))<1e-9 for k in ('linear_x','linear_y','angular_z'))
if not parked:raise RuntimeError('fresh disarmed zero-command evidence is required')
pose=proof.get('pose')
if not isinstance(pose,list) or len(pose)!=3 or not all(math.isfinite(v) for v in pose):
 raise RuntimeError('qualified map pose is invalid')
record=dict(id='PROJECT_START',map_id=meta['map_id'],frame='map',pose=pose,yaw_degrees=math.degrees(pose[2]),
 registered_at=time.time(),localization_evidence=str(proof_path),localization_range_m=proof['range_m'],
 scan_map_fraction_within_10cm=fit['fraction_within10cm'],scan_map_p50_m=fit['p50'],
 holdout_pose_peak_to_peak=pp,stationary_disarmed_verified=True,
 repeatability_basis='user intends to place the robot at this physical position for future project starts; re-placement not yet independently tested',
 navigation_verified=False)
path=r/'project_start_pose.json';b.save(path,record)
b.save(b.BASE.parent/'project_start_pose_current.json',record)
meta.update(project_start_pose_binding_valid=True,project_start_pose_map_id=meta['map_id'],
 project_start_pose=str(path),physical_A_binding_valid=False)
b.save(r/'manifest.json',meta)
print(json.dumps(record),flush=True)
