"""Restore saved mapping coordinates and register observation poses from RGB-D."""
import json,pathlib,subprocess,time,uuid,yaml
import baseline as b

def prepare():
    previous=b.session();old=json.loads((previous/'manifest.json').read_text())
    replay=previous/'replay_20261116_160810';proof=json.loads((replay/'result.json').read_text())
    for fault in proof['faults']:
        a,c=fault['previous']['pose'],fault['current']['pose']
        if fault['reason']!='odometry_gap' or sum((x-y)**2 for x,y in zip(a,c))>.0025:
            raise RuntimeError('mapping checkpoint has unexplained discontinuity')
    if proof['rejected'] or proof.get('last_error'):raise RuntimeError('mapping checkpoint has rejected scans')
    sid=uuid.uuid4().hex;out=b.BASE/(time.strftime('%Y%m%d_%H%M%S')+'_observation_points');out.mkdir()
    region=json.loads((previous/'region.json').read_text());region['session_id']=sid
    m=dict(session_id=sid,started_at=time.time(),phase='visual_observation_point_registration',
        recovery_mode=True,recovery_from=str(previous),recovery_checkpoint=str(replay/'reference_checkpoint.npz'),
        recovery_seed_pose=proof['final_pose'],physical_A_binding_valid=False,motion_arm_attempted=False,
        map_id=old['map_id'],reference_manifest=old['reference_manifest'],region_version=region['region_version'],
        localization_max_range_m=8.,speed_limits=dict(linear=.06,angular=.10),
        initialization_basis='saved scan checkpoint; current scan matching and AMCL verification required; no assumed physical repositioning')
    b.save(out/'manifest.json',m);b.save(out/'region.json',region)
    (b.BASE/'active_session.txt').write_text(str(out));print('OBSERVATION_SESSION',out,flush=True)

def start():
    b.LOCALIZATION_RANGE=8.;b.start()
    r=b.session();meta=json.loads((r/'manifest.json').read_text());mapmeta=json.loads(pathlib.Path(meta['reference_manifest']).read_text())
    cfg=yaml.safe_load((b.ROOT/'trace_autonomy/config/nav2.yaml').read_text())
    cfg['amcl']['ros__parameters'].update(laser_max_range=8.,scan_topic='/trace/scan',set_initial_pose=True,
        initial_pose=dict(zip(('x','y','yaw'),mapmeta['final_pose'])))
    (r/'observation_nav2.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
    launch='''from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
 return LaunchDescription([
  Node(package='trace_autonomy',executable='bounded_map',parameters=[{'use_sim_time':True}]),
  Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'yaml_filename':MAP,'use_sim_time':True}]),
  Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[CONFIG]),
  Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server','amcl'],'bond_timeout':4.0}])])
'''.replace('MAP',repr(mapmeta['raw_map_yaml'])).replace('CONFIG',repr(str(r/'observation_nav2.yaml')))
    path=r/'observation_localization.launch.py';path.write_text(launch)
    b.spawn('localization',['ros2','launch',str(path)])
    b.spawn('navigation',['ros2','launch','trace_autonomy','navigation.launch.py'])
    meta.update(relocalization_applied_at=time.time(),relocalization_map_validated=False)
    b.save(r/'manifest.json',meta);b.record(600)
    print('SAVED_MAP_LOCALIZATION_STARTED_DISARMED',flush=True)

if __name__=='__main__':
 import sys
 if sys.argv[1]=='prepare':prepare()
 elif sys.argv[1]=='start':start()
 else:raise ValueError(sys.argv[1])
