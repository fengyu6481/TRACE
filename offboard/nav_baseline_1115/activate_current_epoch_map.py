"""Bind a versioned measured-odometry map to the still-running site epoch.

Does not arm the robot. Fresh map/sensor acceptance remains mandatory in navigate.
"""
import json, math, pathlib, time
import yaml
import baseline as b

r=b.session();m=json.loads((r/'manifest.json').read_text())
anchor=json.loads((r/'site_anchor_current.json').read_text())
recovery=json.loads((r/'four_metre_odometry_recovery.json').read_text())
mp=r/'current_epoch_odom_map';proof=json.loads((mp/'result.json').read_text())
if proof['input_trials']!=['20261120_163846'] or proof['paired_scans']<100:
    raise RuntimeError('unexpected map provenance')
if not recovery['original_odom_frame_retained'] or anchor['session_id']!=m['session_id']:
    raise RuntimeError('site odometry epoch not preserved')
health=json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'))
if abs(time.time()-health['stamp'])>3 or health['last']['/trace/gate_state']['armed']:
    raise RuntimeError('must be freshly parked/disarmed')
identity=json.loads(b.remote_python("""import json,pathlib
p=pathlib.Path('/proc/420/stat').read_text().split()
print(json.dumps({'boot':pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'ticks':p[21]}))"""))
if identity!={'boot':anchor['robot_boot_id'],'ticks':anchor['hardware_start_ticks']}:
    raise RuntimeError('robot hardware epoch changed; site anchor invalid')
odom=json.loads((r/'line_odometry_health.json').read_text())
if abs(time.time()-odom['stamp'])>3 or odom['max_range']!=4.0 or odom.get('error'):
    raise RuntimeError('four metre odometry not currently healthy')

b.save(r/'manifest_before_current_epoch_map.json',m)
for name in ('navigation','localization'):b.end_group(name)
b.save(mp/'manifest.json',dict(proof,session_id=m['session_id'],site_anchor=str(r/'site_anchor_current.json'),scope='current uninterrupted odometry epoch only'))
tf=proof['map_from_odom']
launch='''from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
 return LaunchDescription([
  Node(package='tf2_ros',executable='static_transform_publisher',name='trace_local_scan_anchor',arguments=ANCHOR),
  Node(package='trace_autonomy',executable='bounded_map',parameters=[{'use_sim_time':True}]),
  Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'yaml_filename':MAP,'use_sim_time':True}]),
  Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server'],'bond_timeout':4.0}])])
'''.replace('ANCHOR',repr(['--x',str(tf[0]),'--y',str(tf[1]),'--z','0','--yaw',str(tf[2]),'--frame-id','map','--child-frame-id','odom'])).replace('MAP',repr(proof['raw_map_yaml']))
lp=r/'current_epoch_localization.launch.py';lp.write_text(launch)

# Keep source defaults; use an explicit recorded configuration for this visit.
cfg=yaml.safe_load((b.ROOT/'trace_autonomy/config/nav2.yaml').read_text())
cfg['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']=.10
np=r/'current_epoch_nav2.yaml';np.write_text(yaml.safe_dump(cfg,sort_keys=False))
navsrc=(b.ROOT/'trace_autonomy/launch/navigation.launch.py').read_text()
navsrc=navsrc.replace("params=s+'/config/nav2.yaml'",'params='+repr(str(np)))
nl=r/'current_epoch_navigation.launch.py';nl.write_text(navsrc)

def compose(a,p):
 c=math.cos(a[2]);s=math.sin(a[2]);return [a[0]+c*p[0]-s*p[1],a[1]+s*p[0]+c*p[1],math.atan2(math.sin(a[2]+p[2]),math.cos(a[2]+p[2]))]
sa=anchor['site_from_odom'];c=math.cos(sa[2]);s=math.sin(sa[2]);inv=[-c*sa[0]-s*sa[1],s*sa[0]-c*sa[1],-sa[2]]
points={}
for name,site in [('P1A',[.5,3.,0.]),('P1B',[1.5,3.,math.pi])]:
 od=compose(inv,site);pose=compose(tf,od)
 record={'id':name,'region':'P1','region_site_center':[1.,3.],'site_pose':site,'pose':pose,'odom_pose':od,'frame':'map','map_id':proof['map_id'],'session_id':m['session_id'],'site_anchor_version':anchor['version'],'registered_at':time.time(),'navigation_verified':False,'independent_metric_calibration':False,'arrival_view_verified':False,'source':'user specified site coordinates transformed through retained same-epoch site anchor'}
 old=r/'observation_points'/(name+'.json')
 if old.exists():b.save(r/'observation_points'/(name+'_before_current_epoch_map.json'),json.loads(old.read_text()))
 b.save(old,record);points[name]=record
m.update(map_id=proof['map_id'],reference_manifest=str(mp/'manifest.json'),fixed_local_map_anchor=tf,
 current_epoch_navigation_map={'map_id':proof['map_id'],'provenance':str(mp/'result.json'),'activated_at':time.time()},
 current_session_site_map_binding=True,localization_max_range_m=4.0,
 local_anchor_scope='same uninterrupted measured-odometry epoch; not reboot or global relocalization acceptance',
 amcl_navigation_validated=False,static_check_passed=False,motion_permitted=False,
 navigation_status='CURRENT_EPOCH_MAP_ACTIVATED_PENDING_FRESH_ACCEPTANCE')
b.save(r/'manifest.json',m)
b.spawn('localization',['ros2','launch',str(lp)])
b.spawn('navigation',['ros2','launch',str(nl)])
print(json.dumps({'map_id':m['map_id'],'P1A_target':points['P1A']['pose'],'activation':'disarmed; still requires fresh static acceptance'}),flush=True)
