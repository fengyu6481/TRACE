import json
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
def setup(context):
    path=LaunchConfiguration('manifest').perform(context)
    with open(path) as f:m=json.load(f)
    p=m['final_pose'];s=get_package_share_directory('trace_autonomy')
    return [
        Node(package='trace_autonomy',executable='bounded_map',output='screen'),
        Node(package='nav2_map_server',executable='map_server',name='map_server',
            parameters=[{'yaml_filename':m['raw_map_yaml'],'use_sim_time':False}],output='screen'),
        Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[s+'/config/nav2.yaml',
            {'set_initial_pose':True,'initial_pose.x':p[0],'initial_pose.y':p[1],'initial_pose.yaw':p[2],'scan_topic':'/trace/scan'}],
            output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='trace_localization_lifecycle',
            parameters=[{'autostart':True,'node_names':['map_server','amcl'],'bond_timeout':4.0}],output='screen')]
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('manifest'),OpaqueFunction(function=setup)])
