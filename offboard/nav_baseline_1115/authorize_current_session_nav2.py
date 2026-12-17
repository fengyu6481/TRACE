import json, math, pathlib, time
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text())
proof=json.loads((r/'site_navigation_localization_proof.json').read_text())
if proof.get('session_id')!=meta.get('session_id') or proof.get('map_id')!=meta.get('map_id') or time.time()-proof.get('at',0)>180:
    raise RuntimeError('current-session localization proof is missing or stale')
checks=sorted(r.glob('static_check_*.json'),key=lambda p:p.stat().st_mtime)
if not checks: raise RuntimeError('full-load static check missing')
check=json.loads(checks[-1].read_text())
if not check.get('passed') or check.get('seconds',0)<60 or time.time()-check.get('finished_at',0)>180:
    raise RuntimeError('fresh 60-second static acceptance is required')
if check.get('session_id')!=meta['session_id'] or check.get('map_id')!=meta['map_id']:
    raise RuntimeError('static check map/session mismatch')
if check.get('duplicates') or check.get('tf_publishers')!={'map->odom':1,'odom->base_footprint':1}:
    raise RuntimeError('duplicate or incomplete TF chain')
if check.get('scan_map_distance',{}).get('fraction_within_10cm',0)<.9 or check.get('scan_map_distance',{}).get('rays',0)<60:
    raise RuntimeError('AMCL scan/map fit below the qualified threshold')
if max(check.get('map_pose_pp',[99,99,99]))>.02 or check.get('map_pose_pp',[99,99,99])[2]>math.radians(2):
    raise RuntimeError('AMCL pose stability below threshold')
anchor=json.loads((r/'site_anchor_current.json').read_text())
if anchor.get('site_frame')!=proof.get('site_frame') or anchor.get('session_id')!=meta['session_id']:
    raise RuntimeError('physical site frame changed')
target=proof['target_map_pose'];site=proof['site_from_map']
c,s=math.cos(site[2]),math.sin(site[2])
target_xy=[site[0]+c*target[0]-s*target[1],site[1]+s*target[0]+c*target[1]]
if math.dist(target_xy,proof['target_site_pose'][:2])>.03:
    raise RuntimeError('map/site target conversion mismatch')
health=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-health['stamp']>3:
    raise RuntimeError('robot health stale')
last=health['last'];gate=last['/trace/gate_state'];motors=last['/ros_robot_controller/set_motor']
if gate['armed'] or any(abs(speed)>1e-9 for _,speed in motors['motor_rps']):
    raise RuntimeError('robot must remain disarmed with zero motor commands before Nav2 startup')
record={'id':'PROJECT_START','map_id':meta['map_id'],'frame':'map','pose':proof['current_session_map_pose'],
 'site_pose_from_anchor':[.4,.4,math.pi/2],'registered_at':time.time(),
 'localization_evidence':str(r/'site_navigation_localization_proof.json'),
 'static_acceptance':str(checks[-1]),'scope':'this stationary session start only',
 'repeatability_basis':'user supplied the current physical chassis coordinate and heading; this is not a future-start or reboot guarantee',
 'navigation_verified':False}
start=r/'project_start_pose.json';b.save(start,record);b.save(b.BASE.parent/'project_start_pose_current.json',record)
proof.update(static_check=str(checks[-1]),static_check_finished_at=check['finished_at'],
             static_check_map_pose_pp=check['map_pose_pp'],static_check_scan_fit=check['scan_map_distance'],
             current_session_navigation_ready=True,global_relocalization_validated=False)
b.save(r/'site_navigation_localization_proof.json',proof)
meta.update(old_map_localization_qualified=True,
 old_map_localization_qualification_scope='current session only, based on three repeated 4m global scan fits, AMCL, and a passed 60s full-load static check',
 current_session_site_map_binding=True,global_relocalization_validated=False,
 project_start_pose_binding_valid=True,project_start_pose_map_id=meta['map_id'],
 project_start_pose=str(start),physical_A_binding_valid=False,
 static_check_passed=True,static_check_file=str(checks[-1]),motion_permitted=False)
b.save(r/'manifest.json',meta)
p=b.spawn('navigation',['ros2','launch','trace_autonomy','navigation.launch.py'])
time.sleep(2)
if p.poll() is not None:
    raise RuntimeError('Nav2 launch exited; inspect navigation.log')
print(json.dumps({'status':'NAV2_STARTED_DISARMED','static_check':str(checks[-1]),
 'target_map':target,'target_site':proof['target_site_pose'],'nav2_pid':p.pid,
 'current_session_only':True,'global_relocalization_validated':False,'robot_gate_armed':False},ensure_ascii=False))