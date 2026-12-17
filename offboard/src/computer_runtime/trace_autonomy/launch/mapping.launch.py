import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    s=get_package_share_directory('trace_autonomy')
    return LaunchDescription([
        Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',
             output='screen',parameters=[s+'/config/slam.yaml']),
        Node(package='trace_autonomy',executable='bounded_map',parameters=[{'use_sim_time':True}],output='screen')])
