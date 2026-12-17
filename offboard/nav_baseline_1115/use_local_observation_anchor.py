"""Use the measured scan anchor for this short local survey; no AMCL claim."""
import json,pathlib,time
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());anchor=meta['map_to_original_odom']
state=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if time.time()-state['stamp']>3 or state['last']['/trace/gate_state']['armed']:raise RuntimeError('must remain freshly disarmed')
for name in ('navigation','localization'):b.end_group(name)
mapmeta=json.loads(pathlib.Path(meta['reference_manifest']).read_text())
launch='''from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
 return LaunchDescription([
  Node(package='tf2_ros',executable='static_transform_publisher',name='trace_local_scan_anchor',arguments=ANCHOR),
  Node(package='trace_autonomy',executable='bounded_map',parameters=[{'use_sim_time':True}]),
  Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'yaml_filename':MAP,'use_sim_time':True}]),
  Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server'],'bond_timeout':4.0}])])
'''.replace('ANCHOR',repr(['--x',str(anchor[0]),'--y',str(anchor[1]),'--z','0','--yaw',str(anchor[2]),'--frame-id','map','--child-frame-id','odom'])).replace('MAP',repr(mapmeta['raw_map_yaml']))
path=r/'local_scan_anchor.launch.py';path.write_text(launch)
b.spawn('localization',['ros2','launch',str(path)]);b.spawn('navigation',['ros2','launch','trace_autonomy','navigation.launch.py'])
meta.update(fixed_local_map_anchor=anchor,local_anchor_scope='this short supervised session only; no cross-reboot/global relocalization acceptance',amcl_navigation_validated=False)
b.save(r/'manifest.json',meta);print('MEASURED_LOCAL_SCAN_ANCHOR_ACTIVE_DISARMED',anchor,flush=True)
