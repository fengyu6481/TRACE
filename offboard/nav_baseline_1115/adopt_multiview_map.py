"""Load offline auxiliary map at current unchanged physical stop; never reset odom."""
import json,time,hashlib,shutil,baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());src=r/'offline_multiview_mapping_range8'
info=json.loads((src/'result.json').read_text());check=json.loads((src/'candidate_check.json').read_text())
if check['minimum']<.9 or check['coverage']['B']['unknown'] or check['coverage']['B']['occupied']:raise RuntimeError('offline candidate insufficient')
health=json.loads(baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
last=health['last']
if last['/trace/gate_state']['armed'] or any(abs(last['/trace/driver_cmd'][k])>1e-6 for k in ('linear_x','linear_y','angular_z')):raise RuntimeError('not disarmed zero')
baseline.end_group('navigation');baseline.end_group('localization')
mp=r/'map_v2';mp.mkdir(exist_ok=False)
for name in ('raw.pgm','raw_grid.json'):shutil.copyfile(src/name,mp/name)
import yaml
cfg=yaml.safe_load((src/'raw.yaml').read_text());cfg['image']='raw.pgm';(mp/'raw.yaml').write_text(yaml.safe_dump(cfg))
manifest={'map_id':info['map_id'],'raw_map_yaml':str(mp/'raw.yaml'),'final_pose':info['final_pose'],'A_pose':[0.,0.,0.],
 'created_at':time.time(),'mode':'offline_recorded_assisted_multiview_slam','not_autonomous_mapping_acceptance':True,
 'region_version':meta['region_version'],'mapping_max_range_m':8.,'localization_max_range_m':3.,
 'origin_basis':'same session physically aligned A; recordings at A and observed 25cm movement',
 'initialization_basis':'offline SLAM final map pose from the same stopped chassis; odometry process and origin retained',
 'previous_map_id':meta['map_id'],'source_result':str(src/'result.json'),
 'hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in mp.glob('raw.*')}}
baseline.save(mp/'manifest.json',manifest)
meta.update(reference_manifest=str(mp/'manifest.json'),map_id=manifest['map_id'],map_changed_after_short_motion=True,baseline_acceptance_complete=False)
baseline.save(r/'manifest.json',meta);baseline.localize();print('MULTIVIEW_MAP_LOADED_DISARMED_ODOM_RETAINED',manifest['map_id'])
