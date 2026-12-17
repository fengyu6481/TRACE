"""Parked activation of scan-corrected map and tighter Nav2 terminal control."""
import json,math,pathlib,time,py_compile
import numpy as np,yaml
import baseline as b
r=b.session();m=json.loads((r/'manifest.json').read_text());mp=r/'precision_slam_reconstruction';proof=json.loads((mp/'result.json').read_text());audit=json.loads((r/'precision_scan_localization.json').read_text());site=json.loads((r/'site_anchor_current.json').read_text());sa=site['site_from_odom']
if audit['map_id']!=proof['map_id'] or not audit['passed'] or time.time()-audit['at']>180 or audit['session_id']!=m['session_id']:raise RuntimeError('fresh held-out map pose not qualified')
rows=json.loads((mp/'corrected_poses.json').read_text());first=rows[0]
if np.max(np.abs(np.array(first['map'])-first['odom']))>1e-6:raise RuntimeError('map origin no longer preserves registered site anchor')
h=json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'))
if abs(time.time()-h['stamp'])>3 or h['last']['/trace/gate_state']['armed'] or any(x[1]!=0 for x in h['last']['/ros_robot_controller/set_motor']['motor_rps']):raise RuntimeError('fresh parked state required')
identity_query="import json,pathlib; pid="+str(site['hardware_pid'])+"; print(json.dumps({'boot':pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'ticks':pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[21]}))"
identity=json.loads(b.remote_python(identity_query))
if identity!={'boot':site['robot_boot_id'],'ticks':site['hardware_start_ticks']}:raise RuntimeError('robot epoch changed')
def comp(a,p):
 c,s=math.cos(a[2]),math.sin(a[2]);return [a[0]+c*p[0]-s*p[1],a[1]+s*p[0]+c*p[1],math.atan2(math.sin(a[2]+p[2]),math.cos(a[2]+p[2]))]
def inv(a):
 c,s=math.cos(a[2]),math.sin(a[2]);return [-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2]]
tf=comp(audit['pose'],inv(audit['current_odom']))
new_site_from_odom=comp(sa,tf)
b.save(r/'manifest_before_precision_calibration.json',m)
for name in ('navigation','localization'):b.end_group(name)
b.save(mp/'manifest.json',dict(proof,session_id=m['session_id'],map_from_odom=tf,site_from_map=sa,initial_map_pose=first['map'],initial_odom_pose=first['odom'],site_anchor_evidence=str(r/'site_anchor_current.json'),candidate_live_audit=audit,independent_metric_calibration=False,scope='same odometry epoch; scan correction initialized from actual first recorded pose'))
region=json.loads((b.ROOT/'autonomy_region.json').read_text());b.save(r/'region_before_precision_calibration.json',region)
corners=[comp(inv(new_site_from_odom),p+[0.])[:2] for p in ([0.,0.],[3.,0.],[3.,4.],[0.,4.])]
region.update(site_from_odom=new_site_from_odom,site_polygon_odom=corners,xmin=min(p[0] for p in corners),xmax=max(p[0] for p in corners),ymin=min(p[1] for p in corners),ymax=max(p[1] for p in corners),source='user confirmed site bounds transformed through scan-corrected map and preserved initial physical anchor',written_at=time.time())
for zone in region.get('navigation_keepouts_odom',[]):zone['pose']=comp(inv(new_site_from_odom),zone['site_center']+[0.])
region_path=b.ROOT/'autonomy_region.json';b.save(region_path,region)
remote_report=b.remote_python("import pathlib,json; p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json'); old=p.read_text(); backup=pathlib.Path("+repr(m['robot_runtime']+'/region_before_precision_calibration.json')+"); backup.write_text(old); p.write_text("+repr(json.dumps(region,ensure_ascii=False,indent=2))+"); print(json.dumps({'region_updated':str(p),'session_id':json.loads(p.read_text())['session_id']}))")
b.save(r/'precision_region_update.json',{'computer_region':region,'robot_update':json.loads(remote_report),'site_from_map':sa,'site_from_odom':new_site_from_odom})
for name in ('P1A','P1B'):
 p=r/'observation_points'/(name+'.json');record=json.loads(p.read_text());b.save(r/'observation_points'/(name+'_before_precision_calibration.json'),record);record.update(map_id=proof['map_id'],pose=comp(inv(sa),record['site_pose']),odom_pose=comp(inv(tf),comp(inv(sa),record['site_pose'])),map_version_note='scan-corrected SLAM map preserves initial site/map origin; current odometry drift corrected separately');b.save(p,record)
lp=r/'precision_localization.launch.py'
text=(r/'current_epoch_localization.launch.py').read_text();text=text.replace(repr(json.loads(pathlib.Path(m['reference_manifest']).read_text())['raw_map_yaml']),repr(proof['raw_map_yaml']))
start=text.index('arguments=')+len('arguments=');end=text.index('),',start)
text=text[:start]+repr(['--x',str(tf[0]),'--y',str(tf[1]),'--z','0','--yaw',str(tf[2]),'--frame-id','map','--child-frame-id','odom'])+text[end:];lp.write_text(text);py_compile.compile(str(lp),doraise=True)
cfgpath=r/'current_epoch_nav2.yaml';cfg=yaml.safe_load(cfgpath.read_text());b.save(r/'controller_before_precision_calibration.json',cfg['controller_server']['ros__parameters'])
cp=cfg['controller_server']['ros__parameters'];cp['general_goal_checker'].update(xy_goal_tolerance=.025,yaw_goal_tolerance=math.radians(2),stateful=True)
cp['FollowPath'].update(desired_linear_vel=.05,min_approach_linear_velocity=.01,regulated_linear_scaling_min_speed=.01,rotate_to_heading_angular_vel=.06,lookahead_dist=.15,min_lookahead_dist=.10,max_lookahead_dist=.25)
cp['progress_checker'].update(required_movement_radius=.02,required_movement_angle=.05,movement_time_allowance=30.)
cfg['planner_server']['ros__parameters']['GridBased']['tolerance']=.025
cfgpath.write_text(yaml.safe_dump(cfg,sort_keys=False))
m.update(map_id=proof['map_id'],reference_manifest=str(mp/'manifest.json'),fixed_local_map_anchor=tf,current_epoch_navigation_map={'map_id':proof['map_id'],'provenance':str(mp/'result.json'),'activated_at':time.time()},site_from_map=sa,current_site_from_odom=new_site_from_odom,user_site_region=region,P1_navigation_keepout=region.get('navigation_keepouts_odom',[None])[0],current_session_site_map_binding=True,localization_max_range_m=audit['range_m'],localization_launch=str(lp),navigation_precision={'xy_controller_m':.025,'yaw_controller_deg':2.,'xy_settled_acceptance_m':.03,'yaw_settled_acceptance_deg':3.,'independent_metric_calibration':False},motion_permitted=False,static_check_passed=False,navigation_status='SCAN_CORRECTION_AND_PRECISION_CONTROLLER_PENDING_ACCEPTANCE')
b.save(r/'manifest.json',m);b.spawn('localization',['ros2','launch',str(lp)]);b.spawn('navigation',['ros2','launch',str(r/'current_epoch_navigation.launch.py')])
print(json.dumps({'map_id':m['map_id'],'map_from_odom':tf,'site_from_map':sa,'navigation_precision':m['navigation_precision'],'no_motion':True}))
