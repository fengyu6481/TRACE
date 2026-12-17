"""Record a reviewed arrival image without claiming automatic search success."""
import argparse,json,math,pathlib,time,py_compile
import baseline as b
p=argparse.ArgumentParser();p.add_argument('--point',choices=['P1A','P1B'],required=True);p.add_argument('--state',choices=['VISIBLE_TARGET','UNOBSERVABLE'],required=True);p.add_argument('--basis',required=True);a=p.parse_args()
r=b.session();m=json.loads((r/'manifest.json').read_text());vp=pathlib.Path(m['last_'+a.point+'_visit']);v=json.loads(vp.read_text());gp=pathlib.Path(v['goal_result']);g=json.loads(gp.read_text())
if not v['navigation_passed'] or not v['stationary_pose_stable'] or g['action_status']!=4 or v['map_id']!=m['map_id']:raise RuntimeError('qualified current-map arrival required')
h=json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'));last=h['last']
if abs(time.time()-h['stamp'])>3 or last['/trace/gate_state']['armed'] or any(x[1]!=0 for x in last['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('robot must remain parked')
b.save(vp.parent/'hardware_final.json',h)
v.update(observation_state=a.state,state_reason=a.basis,assessment_method='assistant visual review of fresh arrival image; not automatic detector/visibility calibration acceptance',automatic_search_episode_success=False,planning_constraint=m.get('P1_navigation_keepout'),finalized_at=time.time());b.save(vp,v)
point=r/'observation_points'/(a.point+'.json');record=json.loads(point.read_text());record.update(last_visit=str(vp),last_visit_navigation_passed=True,last_visit_red_block_visible=a.state=='VISIBLE_TARGET',navigation_verified=False);b.save(point,record)
sitepoint=r/'observation_points/site_coordinates'/(a.point+'.json');s=json.loads(sitepoint.read_text());s.update(last_visit=str(vp),last_visit_navigation_passed=True,last_visit_red_block_visible=a.state=='VISIBLE_TARGET');b.save(sitepoint,s)
regpath=b.BASE.parent/'observation_points_current.json';reg=json.loads(regpath.read_text())
for item in reg['points']:
 if item['id']==a.point:item.update(last_visit=str(vp),last_visit_navigation_passed=True,last_visit_red_block_visible=a.state=='VISIBLE_TARGET')
reg.update(updated_at=time.time(),P1_navigation_keepout=m.get('P1_navigation_keepout'));b.save(regpath,reg)
poses=g['poses'];length=sum(math.hypot(q[1]-p[1],q[2]-p[2]) for p,q in zip(poses,poses[1:]))
result={'point':a.point,'site_target':record['site_pose'],'map_id':m['map_id'],'session_id':m['session_id'],'goal_result':str(gp),'arrival_observation':str(vp),'action_status':4,'navigation_passed':True,'position_residual_m':g['position_error'],'yaw_residual_deg':math.degrees(g['yaw_error']),'elapsed_seconds':g['elapsed_from_accept'],'odom_path_length_including_noise_m':length,'frames':v['frames'],'observation_state':a.state,'parked_disarmed_zero_motors':True,'independent_metric_errors':None,'depth_box_detection_verified':False,'known_region_keepout_used':True,'scope':'current continuous odometry epoch only; no reboot/global relocalization acceptance'}
b.save(r/(a.point+'_completed_navigation_summary.json'),result)
handoff=r/'P1A_REPAIR_HANDOFF.md'
if handoff.exists() and a.point=='P1B':
 text=handoff.read_text().replace('- P1B is registered to the new map, but has not been navigated to or verified. Do not start another motion without a user request and a fresh full-load preflight.','- P1B has one successful autonomous Nav2 arrival and fresh visual observation in this same epoch. See P1B_completed_navigation_summary.json. Repeatability and independent metric accuracy remain unverified.')
 handoff.write_text(text)
(r/(a.point+'_VISIT_HANDOFF.md')).write_text('# '+a.point+' completed in the current continuous epoch\n\n'+json.dumps(result,ensure_ascii=False,indent=2)+'\n\nThe P1 box yielded no valid nearby depth obstacle points before this visit. An explicit site rectangle x=[0.85,1.15], y=[2.8,3.2] was added as a planning keepout in the actual computer bounded_map source and current region configuration. It is a navigation constraint around the known target region, not a measured box footprint or an accepted automatic obstacle detection result. Nav2 generated its own 2.39 m route around that region. Camera/depth streams and motor stop evidence are preserved with the visit. The current map/odom/site anchor must not be reused after reset, reboot, or manual relocation without registration. Any next navigation needs a fresh full-load static check.\n')
m.update(navigation_status=a.point+'_NAV2_SUCCEEDED_'+a.state+'_PARKED',motion_permitted=False,static_check_passed=False,last_navigation_summary=str(r/(a.point+'_completed_navigation_summary.json')));b.save(r/'manifest.json',m)
for name in ('capture_P1A_arrival','plan_observation_visit','audit_P1_obstacle','configure_P1_keepout','finalize_observation_visit'):py_compile.compile(str(b.TOOLS/(name+'.py')),doraise=True)
print(json.dumps(result),flush=True)
