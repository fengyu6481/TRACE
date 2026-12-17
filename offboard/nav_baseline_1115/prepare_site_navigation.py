import json, math, pathlib, time, subprocess
import numpy as np, yaml
import baseline as b
from scipy.ndimage import distance_transform_edt

r=b.session();meta=json.loads((r/'manifest.json').read_text())
map_meta=json.loads(pathlib.Path(meta['reference_manifest']).read_text())
anchor=json.loads((r/'site_anchor_current.json').read_text())
if anchor.get('session_id')!=meta['session_id'] or meta.get('map_id')!=map_meta.get('map_id'):
    raise RuntimeError('site anchor, session, and saved map identities must agree')
reports=[]
for p in [r/'scan_map_localization.json']+sorted(r.glob('scan_map_localization_previous_*.json'),key=lambda x:x.stat().st_mtime,reverse=True):
    try: d=json.loads(p.read_text())
    except Exception: continue
    if d.get('session_id')!=meta['session_id'] or d.get('map_id')!=meta['map_id'] or time.time()-d.get('at',0)>600: continue
    near=d.get('results',{}).get('4.0',{})
    pose=d.get('pose') if d.get('passed') else d.get('diagnostic_best_pose')
    if (not pose or not near.get('unique_hypothesis') or near.get('fraction_within10cm',0)<.90
       or near.get('p50',1)>.04 or near.get('rays',0)<120): continue
    reports.append((p,d,near,pose))
    if len(reports)==3: break
if len(reports)<3: raise RuntimeError('need three recent, independent, same-session scan fits')
poses=np.array([x[3] for x in reports]); poses[:,2]=np.unwrap(poses[:,2])
pp=np.ptp(poses,axis=0)
if pp[0]>.07 or pp[1]>.07 or pp[2]>.07: raise RuntimeError('repeated map pose candidates disagree')
pose=np.median(poses,axis=0); pose[2]=math.atan2(math.sin(pose[2]),math.cos(pose[2])); pose=[float(v) for v in pose]
latest=reports[0][1]
if time.time()-latest['at']>180: raise RuntimeError('latest map fit is stale')
health=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
now=time.time();last=health['last'];gate=last['/trace/gate_state'];motors=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
if now-health['stamp']>3 or gate['armed'] or any(abs(speed)>1e-9 for _,speed in motors['motor_rps']) or any(abs(cmd[k])>1e-9 for k in ('linear_x','linear_y','angular_z')):
    raise RuntimeError('robot must be freshly verified disarmed with zero commands')
if math.dist(latest['current_odom'][:2],reports[0][1]['current_odom'][:2])>.02:
    raise RuntimeError('odom drifted after scan fit; recapture localization')
def compose(a,b):
    c,s=math.cos(a[2]),math.sin(a[2]);return [a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2]]
def inverse(a):
    c,s=math.cos(a[2]),math.sin(a[2]);return [-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2]]
map_from_odom=compose(pose,inverse(latest['current_odom']))
site_from_map=compose(anchor['site_from_odom'],inverse(map_from_odom))
target_site=[.5,3.,0.]
target_map=compose(inverse(site_from_map),target_site)
grid_path=pathlib.Path(map_meta['raw_map_yaml']).parent/'raw_grid.json'
grid=json.loads(grid_path.read_text());g=np.array(grid['data'],dtype=np.int16).reshape(grid['height'],grid['width'])
res=grid['resolution'];ox,oy=grid['origin'][:2]
def cell(x,y):
    i=int((x-ox)/res);j=int((y-oy)/res)
    return (i,j,int(g[j,i])) if 0<=i<g.shape[1] and 0<=j<g.shape[0] else None
steps=[(1-t)*np.asarray(pose[:2])+t*np.asarray(target_map[:2]) for t in np.linspace(0,1,101)]
cells=[cell(*p) for p in steps]
if any(c is None or c[2]<0 or c[2]>25 for c in cells): raise RuntimeError('P1A route leaves known-free saved map cells')
clearance=distance_transform_edt(g<=25)*res-res/math.sqrt(2)
if any(clearance[c[1],c[0]]<.32 for c in cells): raise RuntimeError('P1A route does not preserve 0.32m chassis clearance in mapped free space')
proof={
 'at':time.time(),'session_id':meta['session_id'],'map_id':meta['map_id'],'site_frame':anchor['site_frame'],
 'source':'three recent repeated stationary global scan fits plus user-measured current-epoch site anchor',
 'scan_files':[str(x[0]) for x in reports],'scan_fit_poses':[x[3] for x in reports],
 'scan_pose_peak_to_peak':pp.tolist(),'scan_match_fractions_4m':[x[2]['fraction_within10cm'] for x in reports],
 'global_relocalization_validated':False,'current_session_map_pose':pose,
 'current_odom_pose':[float(v) for v in latest['current_odom']],'map_from_odom':map_from_odom,'site_from_map':site_from_map,
 'target_site_pose':target_site,'target_map_pose':[float(v) for v in target_map],'path_known_free':True,
 'path_clearance_min_m':float(min(clearance[c[1],c[0]] for c in cells)),
 'motion_permitted':False,'navigation_status':'AMCL localization pending full-load static check'
}
b.save(r/'site_navigation_localization_proof.json',proof)
cfg=yaml.safe_load((b.ROOT/'trace_autonomy/config/nav2.yaml').read_text())
cfg['amcl']['ros__parameters'].update(laser_max_range=4.,scan_topic='/trace/scan',set_initial_pose=True,
    initial_pose=dict(zip(('x','y','yaw'),pose)),initial_cov_xx=.01,initial_cov_yy=.01,initial_cov_aa=.007615)
cfgpath=r/'site_navigation_nav2.yaml';cfgpath.write_text(yaml.safe_dump(cfg,sort_keys=False))
map_yaml=map_meta['raw_map_yaml']
launch=f'''from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
 return LaunchDescription([
  Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{{'yaml_filename':{map_yaml!r},'use_sim_time':True}}],output='screen'),
  Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[{str(cfgpath)!r}],output='screen'),
  Node(package='trace_autonomy',executable='bounded_map',output='screen'),
  Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',parameters=[{{'use_sim_time':True,'autostart':True,'node_names':['map_server','amcl'],'bond_timeout':4.0}}],output='screen')])
'''
launchpath=r/'site_navigation_localization.launch.py';launchpath.write_text(launch)
processes=subprocess.check_output(['ps','-eo','args'],text=True)
if str(launchpath) not in processes:
    b.spawn('localization',['ros2','launch',str(launchpath)])
else:
    print('REUSING_EXISTING_SESSION_AMCL',flush=True)
meta.update(site_navigation_localization_proof=str(r/'site_navigation_localization_proof.json'),
            site_map_localization_binding_valid=False,site_navigation_localization_started_at=time.time(),
            motion_permitted=False)
b.save(r/'manifest.json',meta)
print(json.dumps({'status':'AMCL_STARTED_DISARMED','proof':str(r/'site_navigation_localization_proof.json'),
 'pose_map':pose,'target_map':[float(v) for v in target_map],'path_clearance_min_m':proof['path_clearance_min_m'],
 'scan_pose_peak_to_peak':pp.tolist(),'scan_match_fractions_4m':proof['scan_match_fractions_4m']},ensure_ascii=False))