"""Preserve repairs and the scoped autonomous arrival without erasing failures."""
import hashlib,json,math,pathlib,time,py_compile
import baseline as b
r=b.session();m=json.loads((r/'manifest.json').read_text());visitpath=pathlib.Path(m['last_P1A_visit']);v=json.loads(visitpath.read_text())
if not v['navigation_passed'] or not v['parked_disarmed_zero_motors']:raise RuntimeError('successful parked visit required')
v.update(observation_state='VISIBLE_TARGET',state_reason='assistant visually reviewed the fresh native RGB image: a red cuboid is clearly visible on the box at the bottom centre',assessment_method='assistant visual review of fresh arrival image; not an automatic detector/visibility-calibration acceptance',automatic_search_episode_success=False)
b.save(visitpath,v)
checks=sorted(r.glob('static_check_*.json'));cp=checks[-1];c=json.loads(cp.read_text())
if not c['passed'] or c['map_id']!=m['map_id'] or c['finished_at']<v['finished_at']:
 raise RuntimeError('fresh successful post-turn map/sensor check required')

# Make the camera timing repair survive the next intentional launch. Do not
# restart any hardware or reset odometry while the site epoch is in use.
remote=b.remote_python("""import hashlib,json,pathlib,py_compile
p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/launch/robot_offboard.launch.py')
old=p.read_text();new=old.replace("'TRACE_CAMERA_FRAME_STRIDE':'4'","'TRACE_CAMERA_FRAME_STRIDE':'2'")
if new!=old:
 backup=p.with_name(p.name+'.before_stride2_20261120')
 if not backup.exists():backup.write_text(old)
 p.write_text(new)
if "'TRACE_CAMERA_FRAME_STRIDE':'2'" not in p.read_text():raise RuntimeError('camera stride persistence failed')
py_compile.compile(str(p),doraise=True)
print(json.dumps({'path':str(p),'stride':2,'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'source_only_no_process_restart':True}))""")
b.save(r/'persistent_navigation_repairs.json',{'at':time.time(),'robot_camera_launch':json.loads(remote),'computer_odometry_range_m':b.ODOMETRY_RANGE,'computer_entrypoint':str(b.TOOLS/'baseline.py'),'evidence':str(r/'four_metre_odometry_recovery.json'),'old_map_AMCL_failure_not_claimed_repaired':True,'current_map_localization_mode':'current epoch measured odometry with fixed map transform','static_scan_validation':'aggregate acquisition-time TF projections over full check interval; unchanged 90 percent within 10 cm gate; at least 60 scans spanning at least 55 seconds'})
for name in ('baseline','navigate','mapping_session','replay_multiview_mapping','activate_current_epoch_map','capture_P1A_arrival','promote_multiview_map','audit_current_epoch_scan','finalize_P1A_visit'):
 py_compile.compile(str(b.TOOLS/(name+'.py')),doraise=True)

registry=b.BASE.parent/'observation_points_current.json';reg=json.loads(registry.read_text());b.save(r/'point_registry_before_current_epoch_binding.json',reg)
reg.update(map_id=m['map_id'],session_id=m['session_id'],updated_at=time.time(),version='20261120_P1_upright_site_current_epoch_map_v2',map_binding_scope='current uninterrupted odometry epoch only',registration_only=False,last_P1A_visit=str(visitpath),independent_metric_calibration=False)
for p in reg['points']:
 if p['id'] not in ('P1A','P1B'):continue
 record=json.loads((r/'observation_points'/(p['id']+'.json')).read_text())
 p.update(runtime_map_record=str(r/'observation_points'/(p['id']+'.json')),current_map_pose=record['pose'],map_id=m['map_id'],current_epoch_map_binding=True)
 sp=r/'observation_points/site_coordinates'/(p['id']+'.json');site=json.loads(sp.read_text())
 site.update(current_epoch_map_binding={'map_id':m['map_id'],'session_id':m['session_id'],'pose':record['pose'],'runtime_record':p['runtime_map_record'],'validity':'same continuous odometry epoch only'})
 if p['id']=='P1A':
  p.update(last_visit_navigation_passed=True,last_visit=str(visitpath),last_visit_red_block_visible=True)
  site.update(last_visit_navigation_passed=True,last_visit=str(visitpath),last_visit_red_block_visible=True)
 b.save(sp,site)
b.save(registry,reg)
attempts=[]
for p in sorted(r.glob('goal_*P1A*/result.json')):
 g=json.loads(p.read_text());attempts.append({'result':str(p),'map_id':g['map_id'],'passed':g['passed'],'error':g.get('error'),'action_status':g.get('action_status'),'position_error':g.get('position_error'),'yaw_error':g.get('yaw_error')})
summary={'attempts':attempts,'completed_visit':str(visitpath),'static_check_after_turn':str(cp),'old_map_localization_qualified':False,'current_epoch_map_qualified':True,'general_reboot_relocalization_verified':False,'independent_metric_error':None,'all_failures_preserved':True}
b.save(r/'P1A_completed_navigation_summary.json',summary)
m.update(static_check_passed=True,last_static_check=str(cp),odometry_max_range_m=4.0,last_navigation_summary=str(r/'P1A_completed_navigation_summary.json'),navigation_status='P1A_NAV2_SUCCEEDED_RED_BLOCK_VISIBLE_PARKED',motion_permitted=False)
b.save(r/'manifest.json',m)
(r/'P1A_REPAIR_HANDOFF.md').write_text('''# P1A completed, current epoch only

- Initial arrival map: 55453e9498024603b6f4f757ae74c3c9. Current map id and provenance are in manifest reference_manifest; its occupancy coverage was extended with the goal-turn scans, preserving identical coordinates. Scan matching and loop closing disabled during map construction to preserve the measured odom/site relationship.
- Nav2 target: (2.550714225510684, -0.0907885017158326, -1.5763179938116518) in map; user site (0.5, 3, right).
- Action status 4. Position residual 0.07283 m, yaw residual 0.15003 rad (8.60 degrees). These are localization estimates, not independent measurements. Initial displacement was already within tolerance after the prior failed approach; this final successful goal primarily corrected heading.
- Controller position tolerance: 0.10 m, recorded session YAML; yaw tolerance unchanged at 10 degrees.
- Fresh stopped RGB-D: eight synchronized pairs, native image visibly contains the red block on its box. Visual review is separate from automatic search acceptance.
- Chassis disarmed, zero motors at capture completion. Existing failure attempts remain saved.
- Current localization uses one fixed map-to-odom anchor and healthy 4 m laser odometry, replacing drifting AMCL for this continuous session. Old map localization remains unqualified. Never reuse this anchor after reboot, odom reset, or manual repositioning without re-registration.
- Post-turn 60 s static check passed; see manifest last_static_check.
- Fixed the offline SLAM Toolbox outer translation gate: minimum_travel_distance=0 allows real in-place rotation scans to reach mapping. Time and heading filtering remain. Prior map versions missed these scans and their failed post-turn checks remain saved.
- The mobile mapping entrypoint now uses the same rotation-coverage fix and 4 m laser odometry. Existing runtime was left intact.
- Static map verification now uses the full interval of acquisition-time TF projected scans, preserving the 90%/10cm gate and recording individual scan statistics. The previous last-scan-only check is retained as scan_map_distance_last_scan; a final noisy scan no longer replaces the full minute's evidence.
- Persisted entrypoint odometry default 4 m and robot camera launch stride 2. Robot launch source compiled; hardware was not restarted. Current camera recovery is already running with stride 2.
- P1B is registered to the new map, but has not been navigated to or verified. Do not start another motion without a user request and a fresh full-load preflight.
''')
print(json.dumps(summary),flush=True)
