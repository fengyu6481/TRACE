"""Reboot recovery and observation preparation, never authorizes motion."""
import argparse,json,pathlib,time,uuid,subprocess,math
import baseline as b

def prepare():
    previous=b.session();registry=b.BASE.parent/'current_map.json';saved=json.loads(registry.read_text())
    # Stop only the prior registered computer process groups, before reset data.
    names=('site_pose','navigation','localization','collision_lifecycle','collision_monitor','mapping','recorder',
        'depth_obstacles','scan_sync','odom_guard','line_odometry','image_processing','computer_bridge','tunnel','tunnel_images')
    for name in names:
        f=previous/(name+'.process.json')
        if not f.exists():continue
        d=json.loads(f.read_text());p=pathlib.Path('/proc')/str(d['pid'])/'cmdline'
        if p.exists():
            cmd=p.read_bytes().replace(b'\0',b' ').decode(errors='replace')
            tokens=cmd.split()
            trusted=any(k in cmd for k in ('trace_autonomy','slam_toolbox','nav2_','record_offboard_trial','baseline_tunnel_keeper','ssh'))
            trusted=trusted or (name=='localization' and 'ros2' in pathlib.Path(tokens[1]).name and len(tokens)>3 and tokens[2]=='launch' and tokens[3]==str(previous/'observation_localization.launch.py'))
            trusted=trusted or (name=='site_pose' and str(b.TOOLS/'site_pose_runtime.py') in tokens)
            if not trusted:raise RuntimeError('old process identity mismatch '+name)
            b.end_group(name)
    sid=uuid.uuid4().hex;out=b.BASE/(time.strftime('%Y%m%d_%H%M%S')+'_laboratory_observation');out.mkdir()
    nominal=dict(confirmed=False,frame='odom',xmin=-.5,xmax=.5,ymin=-.5,ymax=.5,
        robot_radius=.30,session_id=sid,region_version=sid,
        source='diagnostic placeholder only; physical boundary pending map-frame calibration',
        motion_permitted=False)
    meta=dict(session_id=sid,phase='laboratory_observation_relocalization',started_at=time.time(),
        previous_session=str(previous),map_id=saved['map_id'],reference_manifest=saved['manifest'],
        fresh_mapping_origin_confirmed=True,mapping_region=nominal,
        fresh_origin_basis='new odom frame at current stationary chassis after reboot, not previous mapping start',
        initialization_basis='placement unknown until global scan or new user-measured site anchor qualifies; never infer unchanged pose from restart',
        physical_A_binding_valid=False,motion_arm_attempted=False,movement_started=False,
        localization_max_range_m=4.,initial_map_pose_prior=saved['final_pose'],default_localization_search='global',
        motion_permitted=False,boundary_binding_verified=False,observation_points_deferred=True,
        speed_limits=dict(linear=.06,angular=.10),
        user_feedback=dict(initial_heading_was_correct=True,trajectory_appeared_skewed=True,
            physical_return_position_and_heading_not_exact=True,physical_errors_measured=False,
            intended_boundary='user-drawn axis-aligned red rectangle on saved map; metric binding pending'),
        navigation_relocalization_validated=False,independent_metric_calibration=False)
    b.save(out/'manifest.json',meta);b.save(out/'region.json',nominal)
    subprocess.run(['tar','-czf',str(out/'computer_source_before.tgz'),'-C',str(b.ROOT),
        'trace_autonomy','robot_adapter/bringup_validation','autonomy_region.json'],check=True)
    b.remote('mkdir -p src/trace/backups/lab_observation; tar -czf src/trace/backups/lab_observation/'+sid+'.tgz -C src/trace trace_autonomy autonomy_region.json;')
    b.save(out/'previous_map_registry.json',saved)
    (b.BASE/'active_session.txt').write_text(str(out))
    b.require_exclusive_hardware();print('OBSERVATION_SESSION',out,flush=True)

def start():
    meta=json.loads((b.session()/'manifest.json').read_text());b.LOCALIZATION_RANGE=4.
    if meta['phase']!='laboratory_observation_relocalization':raise RuntimeError('wrong session')
    b.start();p=b.record(600);time.sleep(1)
    if p.poll() is not None:raise RuntimeError('recorder failed')
    print('OBSERVATION_SENSORS_STARTED_DISARMED_NO_MOTION_REGION',flush=True)

def localize():
    import yaml
    r=b.session();meta=json.loads((r/'manifest.json').read_text());proof=json.loads((r/'scan_map_localization.json').read_text())
    if not proof.get('passed') or time.time()-proof['at']>180:raise RuntimeError('fresh qualified measured pose required')
    if proof.get('map_id')!=meta['map_id'] or proof.get('session_id')!=meta['session_id']:raise RuntimeError('scan proof belongs to a different map or session')
    if any(k in subprocess.check_output(['ps','-eo','args'],text=True) for k in ('lib/nav2_amcl/amcl','lib/nav2_map_server/map_server')):
        raise RuntimeError('existing localization owner must be stopped and identity checked before replacement')
    h=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
    if time.time()-h['stamp']>4 or h['last']['/trace/gate_state']['armed']:raise RuntimeError('must be disarmed')
    mm=json.loads(pathlib.Path(meta['reference_manifest']).read_text());pose=proof['pose']
    cfg=yaml.safe_load((b.ROOT/'trace_autonomy/config/nav2.yaml').read_text())
    cfg['amcl']['ros__parameters'].update(laser_max_range=4.,scan_topic='/trace/scan',set_initial_pose=True,
        initial_pose=dict(zip(('x','y','yaw'),pose)),initial_cov_xx=.01,initial_cov_yy=.01,initial_cov_aa=.007615)
    path=r/'observation_nav2.yaml';path.write_text(yaml.safe_dump(cfg,sort_keys=False))
    launch='''from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
 return LaunchDescription([
  Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'yaml_filename':MAP,'use_sim_time':True}]),
  Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[CONFIG]),
  Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server','amcl'],'bond_timeout':4.0}])])
'''.replace('MAP',repr(mm['raw_map_yaml'])).replace('CONFIG',repr(str(path)))
    p=r/'observation_localization.launch.py';p.write_text(launch);b.spawn('localization',['ros2','launch',str(p)])
    meta.update(relocalization_applied_at=time.time(),current_scan_pose=pose,localization_started=True)
    b.save(r/'manifest.json',meta);print('AMCL_STARTED_DISARMED_NO_NAVIGATION',pose,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['prepare','start','localize']);a=p.parse_args()
    globals()[a.stage]()
