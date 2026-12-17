"""Summarize supervised stationary validation; no navigation acceptance or motor operations."""
import hashlib,json,pathlib,sqlite3,time
import cv2,numpy as np
import baseline as b
from trace_autonomy.object_memory import ObjectMemory

r=b.session();meta=json.loads((r/'manifest.json').read_text());p=r/'observation_points'/'P1'
cfgpath=p/'visibility_candidate.json';cfg=json.loads(cfgpath.read_text());cfgsha=hashlib.sha256(cfgpath.read_bytes()).hexdigest()
module=b.ROOT/'trace_autonomy/trace_autonomy/observation_visibility.py';modulesha=hashlib.sha256(module.read_bytes()).hexdigest()
if modulesha!=cfg['implementation_sha256']:raise RuntimeError('frozen implementation mismatch')
spec=[('positive_validation','VISIBLE_TARGET'),('occluded_validation','UNOBSERVABLE'),('clear_validation','CLEAR_NO_TARGET')]
scenes=[];stamps=set();panels=[]
for label,state in spec:
 folder=p/label;f=folder/'visibility_validation.json';d=json.loads(f.read_text())
 if d['config_sha256']!=cfgsha or d['implementation_sha256']!=modulesha or d['map_id']!=meta['map_id'] or d['expected']!=state:raise RuntimeError('validation identity mismatch')
 if not d['passed'] or d['frames']<5 or not all(d['fault_checks'].values()):raise RuntimeError('validation incomplete')
 if not all(x['state']==state for x in d['results']):raise RuntimeError('unexpected state')
 for row in d['results']:
  if row['stamp'] in stamps:raise RuntimeError('reused acquisition stamp')
  stamps.add(row['stamp'])
 scenes.append(dict(scene=label,expected=state,frames=d['frames'],counts=d['counts'],passed=True,report=str(f),report_sha256=hashlib.sha256(f.read_bytes()).hexdigest(),fault_checks=d['fault_checks']))
 im=cv2.imread(str(folder/'native_camera.jpg'));im=cv2.resize(im,(480,360));panel=np.full((420,480,3),245,np.uint8);panel[:360]=im
 cv2.putText(panel,state,(12,386),cv2.FONT_HERSHEY_SIMPLEX,.65,(20,20,20),2)
 cv2.putText(panel,str(d['frames'])+' fresh frames; fixed P1 view',(12,409),cv2.FONT_HERSHEY_SIMPLEX,.46,(50,50,50),1);panels.append(panel)
cv2.imwrite(str(p/'three_state_validation.png'),np.hstack(panels))
fetch_start=time.monotonic()
query="import json,pathlib,time;h=json.loads(pathlib.Path("+repr(meta['robot_runtime']+'/robot_health.json')+").read_text());print(json.dumps(dict(robot_now=time.time(),health=h)))"
state=json.loads(b.remote_python(query));fetch_seconds=time.monotonic()-fetch_start;health=state['health'];last=health['last'];gate=last['/trace/gate_state'];motor=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
fresh=fetch_seconds<8 and 0<=state['robot_now']-health['stamp']<4 and all(0<=health['stamp']-v['time']<2 for v in (gate,motor,cmd))
parked=fresh and gate['armed'] is False and len(motor['motor_rps'])==4 and all(abs(x[1])<1e-9 for x in motor['motor_rps']) and all(abs(cmd[k])<1e-9 for k in ('linear_x','linear_y','angular_z'))
if not parked:raise RuntimeError('current disarmed zero commands verification failed')
report=dict(kind='point_visibility_preliminary_validation',at=time.time(),map_id=meta['map_id'],session_id=meta['session_id'],point_id='P1',status='fixed_view_three_state_preliminary_pass',scenes=scenes,total_fresh_frames=len(stamps),
 denominator_note='sensor frames from three sequential supervised captures; not independent navigation episodes or an autonomous success rate',
 scope='stationary current P1 view, registered support and target neighborhood, same session and lighting; rules frozen before validation captures',
 configuration=str(cfgpath),configuration_sha256=cfgsha,implementation=str(module),implementation_sha256=modulesha,
 fixed_view_three_state_verified=True,visibility_calibrated_for_navigation=False,navigation_verified=False,independent_metric_calibration=False,
 boundary_binding_verified=False,backup_point_registered=False,mission_state_machine_integration_verified=False,task_latest_pointer_updated=False,
 current_state='CLEAR_NO_TARGET',current_state_scope='latest validated P1 capture only; no claim about other regions or future time',
 current_disarmed_zero_commands_verified=parked,hardware_state=health,freshness_check=dict(robot_now=state['robot_now'],request_seconds=fetch_seconds,basis='robot clock for hardware timestamps; monotonic request duration'),
 limitations=['single fixed-view setup','arrival and heading accuracy unverified','no backup viewpoint registered','general floor-region coverage unverified','full autonomous search and latest-object pointer update not exercised'],
 next_steps=['physically bind activity boundary to saved map','register second pose and backup view','verify repeated arrivals and recaptured views'])
eventfile=p/'three_state_validation_event.json';dbpath=b.BASE.parent/'trace_events.sqlite3'
if eventfile.exists():event=json.loads(eventfile.read_text())
else:
 memory=ObjectMemory(dbpath)
 try:key=memory.event(meta['map_id'],'point_visibility_preliminary_validation',report)
 finally:memory.close()
 event=dict(event_id=key,database=str(dbpath));b.save(eventfile,event)
report['persistence']=event;reportfile=p/'three_state_validation_report.json';b.save(reportfile,report)
pointfile=p.parent/'P1.json';point=json.loads(pointfile.read_text());point.update(fixed_view_three_state_verified=True,visibility_calibrated=False,
 visibility_calibration_status='fixed-view preliminary validation passed; arrival and broader-scene validation pending',visibility_validation_report=str(reportfile),
 sampling_status='positive, clear and occluded captures verified with frozen rules',navigation_verified=False)
point['expected_image_region']=dict(image_size=cfg['image_size'],roi=cfg['roi'],target_neighborhood=cfg['target_neighborhood'],scope='current fixed support and target neighborhood',navigation_arrival_verified=False)
point['expected_region_pending']=True;b.save(pointfile,point)
meta.update(observation_registration_status='P1_fixed_view_three_state_preliminary_verified',calibration_next_stage='physical map boundary binding and next observation pose registration before navigation',p1_three_state_report=str(reportfile),motion_permitted=False);b.save(r/'manifest.json',meta)
lines=['# P1 fixed-view preliminary validation','','| State | Fresh frames | Matching |','|---|---:|---:|']
for s in scenes:lines.append('| '+s['expected']+' | '+str(s['frames'])+' | '+str(s['frames'])+' |')
lines+=['','Sensor-frame counts are not independent tasks or navigation success rates.','Scope: current fixed P1 view, support and target neighborhood, map and lighting.','Navigation arrival, independent metric calibration, backup viewpoints and full mission integration remain unverified.','Latest captured scene: CLEAR_NO_TARGET, limited to the checked view.','Fresh hardware evidence: disarmed; four motor commands and driver velocities zero.','Next: physically bind activity boundary, register next pose and backup view, verify arrival and recapture.']
(p/'three_state_validation_report.md').write_text(chr(10).join(lines)+chr(10))
db=sqlite3.connect('file:'+str(dbpath)+'?mode=ro',uri=True);stored=db.execute('SELECT kind,payload FROM autonomy_events WHERE event_id=?',(event['event_id'],)).fetchone();db.close()
assert stored and stored[0]=='point_visibility_preliminary_validation' and json.loads(stored[1])['total_fresh_frames']==len(stamps)
assert json.loads(pointfile.read_text())['fixed_view_three_state_verified'] is True
print(json.dumps(dict(status=report['status'],counts={s['expected']:s['frames'] for s in scenes},total_frames=len(stamps),report=str(reportfile),summary_image=str(p/'three_state_validation.png'),current_disarmed_zero_commands_verified=parked,battery_mv=last.get('/ros_robot_controller/battery',{}).get('millivolts'),navigation_verified=False)))
