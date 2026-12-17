from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    s=get_package_share_directory('trace_autonomy')
    params=s+'/config/nav2.yaml'
    nodes=[]
    for package,exe,name in [
        ('nav2_controller','controller_server','controller_server'),
        ('nav2_planner','planner_server','planner_server'),
        ('nav2_behaviors','behavior_server','behavior_server'),
        ('nav2_bt_navigator','bt_navigator','bt_navigator'),
        ('nav2_collision_monitor','collision_monitor','collision_monitor')]:
        nodes.append(Node(package=package,executable=exe,name=name,parameters=[params],
                          remappings=[('cmd_vel','/trace/nav_cmd')],output='screen'))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
        name='trace_navigation_lifecycle',output='screen',
        parameters=[{'use_sim_time':True,'autostart':True,'node_names':['controller_server','planner_server','behavior_server','bt_navigator','collision_monitor'],'bond_timeout':4.0}]))
    return LaunchDescription(nodes)
