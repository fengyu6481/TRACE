"""Index P1A against its actual saved map; retain P1 compatibility and acceptance limits."""
import hashlib,json,math,pathlib,time
import baseline as b
r=b.session();manifest=json.loads((r/'manifest.json').read_text());folder=r/'observation_points';source=folder/'P1.json'
point=json.loads(source.read_text());current_map=json.loads((b.BASE.parent/'current_map.json').read_text())
if point['map_id']!=manifest['map_id'] or point['map_id']!=current_map['map_id']:raise RuntimeError('current map and point identities disagree')
if not all(math.isfinite(x) for x in point['pose']) or len(point['pose'])!=3:raise RuntimeError('invalid saved pose')
point.update(display_name='P1A',aliases=['P1A'],role='primary_observation_for_region_P1')
b.save(source,point)
alias=dict(id='P1A',canonical_id='P1',canonical_record=str(source),map_id=point['map_id'],frame=point['frame'],pose=point['pose'],
 role=point['role'],record_type='alias_of_registered_point',fixed_view_three_state_verified=point.get('fixed_view_three_state_verified',False),
 navigation_verified=False,independent_metric_calibration=False,arrival_view_verified=False,backup_candidate='P1B',
 evidence_report=point['visibility_validation_report'],note='Same primary parking pose already registered as P1; alias only, no new pose measurement or movement.')
b.save(folder/'P1A.json',alias)
registry=b.BASE.parent/'observation_points_current.json'
if registry.exists():
 old=json.loads(registry.read_text())
 if old.get('map_id')!=point['map_id']:
  archived=registry.with_name('observation_points_previous_'+old.get('map_id','unknown')+'_'+str(time.time_ns())+'.json')
  archived.write_bytes(registry.read_bytes())
index=dict(version='20261120_P1A_registry_v1',updated_at=time.time(),map_id=point['map_id'],session_id=manifest['session_id'],
 coordinate_scope='saved current map; supervised stationary point registration; navigation arrival and cross-reboot reuse not accepted',
 points=[alias],aliases={'P1':'P1A'},backup_candidates=[dict(id='P1B',proposal=str(folder/'P1B_proposal.json'),registered=False,navigation_verified=False)],
 navigation_verified=False,motion_authorized_by_index=False,registration_only=True)
b.save(folder/'observation_points.json',index);b.save(registry,index)
manifest.update(primary_point_display_name='P1A',primary_point_canonical_record=str(source),current_observation_registry=str(registry));b.save(r/'manifest.json',manifest)
check=json.loads(registry.read_text());saved=json.loads((folder/'P1A.json').read_text())
assert check['map_id']==saved['map_id']==manifest['map_id'] and saved['pose']==point['pose'] and not saved['navigation_verified']
print(json.dumps(dict(saved_alias=str(folder/'P1A.json'),canonical=str(source),current_registry=str(registry),map_id=saved['map_id'],pose_map=saved['pose'],yaw_degrees=math.degrees(saved['pose'][2]),fixed_view_three_state_verified=saved['fixed_view_three_state_verified'],navigation_verified=False,stale_registry_replaced_with_backup=True)))
