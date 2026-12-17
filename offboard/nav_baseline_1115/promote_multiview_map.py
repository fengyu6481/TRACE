"""Replace the short-session map after qualifying new heading coverage.

Preserves the achieved goal's original map id and uses the same coordinate frame.
"""
import json,math,time,pathlib
import baseline as b
r=b.session();m=json.loads((r/'manifest.json').read_text());mp=r/'current_epoch_rotation_coverage_map';p=json.loads((mp/'result.json').read_text());audit=json.loads((r/'current_epoch_scan_audit.json').read_text())
if audit['map_folder']!=str(mp) or time.time()-audit['at']>120 or audit['current_metric']['fraction10cm']<.9 or audit['current_metric']['rays']<120:raise RuntimeError('fresh held-out live scan does not qualify multiview map')
old=m['fixed_local_map_anchor'];new=p['map_from_odom']
if max(abs(a-bb) for a,bb in zip(old,new))>1e-8:raise RuntimeError('map coordinates changed; cannot retain achieved goal binding')
h=json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'))
if abs(time.time()-h['stamp'])>3 or h['last']['/trace/gate_state']['armed'] or any(x[1]!=0 for x in h['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('must remain freshly parked')
b.save(r/'manifest_before_multiview_map.json',m)
b.save(mp/'manifest.json',dict(p,session_id=m['session_id'],scope='same continuous odometry epoch only',supersedes_map_id=m['map_id'],map_frame_equal_within=1e-8,heldout_scan_audit=audit))
for name in ('navigation','localization'):b.end_group(name)
lp=r/'current_epoch_localization.launch.py';text=lp.read_text().replace(str(pathlib.Path(m['reference_manifest']).parent/'raw.yaml'),str(mp/'raw.yaml'));lp.write_text(text)
m.update(map_id=p['map_id'],reference_manifest=str(mp/'manifest.json'),current_epoch_navigation_map={'map_id':p['map_id'],'provenance':str(mp/'result.json'),'activated_at':time.time()},fixed_local_map_anchor=new,static_check_passed=False,motion_permitted=False,map_refinement_preserved_frame={'previous_map_id':json.loads((r/'manifest_before_multiview_map.json').read_text())['map_id'],'max_transform_difference':max(abs(a-bb) for a,bb in zip(old,new))},navigation_status='P1A_ARRIVAL_COMPLETED_MULTIVIEW_MAP_PENDING_STATIC_RECHECK')
b.save(r/'manifest.json',m)
for name in ('P1A','P1B'):
 f=r/'observation_points'/(name+'.json');v=json.loads(f.read_text());v['map_id']=p['map_id'];v['map_version_note']='coordinates unchanged; occupancy coverage extended with actual goal-turn scans';b.save(f,v)
b.spawn('localization',['ros2','launch',str(lp)]);b.spawn('navigation',['ros2','launch',str(r/'current_epoch_navigation.launch.py')])
print(json.dumps({'map_id':m['map_id'],'heldout_agreement':audit['current_metric'],'same_coordinates':True,'no_motion':True}))
