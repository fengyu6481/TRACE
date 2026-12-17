import json,os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
 s=get_package_share_directory('trace_autonomy')
 return LaunchDescription([
  *[SetEnvironmentVariable(k,'1') for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')],
  *[DeclareLaunchArgument(k,default_value='0.0') for k in ('origin_x','origin_y','origin_yaw')],
  Node(package='trace_autonomy',executable='image_processing',parameters=[{'use_sim_time':True}],output='screen'),
  Node(package='trace_autonomy',executable='scan_points',parameters=[{'use_sim_time':True}],output='screen'),
  Node(package='rtabmap_odom',executable='icp_odometry',name='trace_icp',parameters=[s+'/config/icp.yaml',{'use_sim_time':True}],remappings=[('scan_cloud','/trace/laser/points'),('scan','/trace/unused_scan'),('odom','/trace/icp/odom')],output='screen'),
  Node(package='trace_autonomy',executable='laser_odom_guard',parameters=[{'use_sim_time':True},{k:ParameterValue(LaunchConfiguration(k),value_type=float) for k in ('origin_x','origin_y','origin_yaw')}],output='screen'),
  Node(package='trace_autonomy',executable='scan_sync',parameters=[{'use_sim_time':True}],output='screen'),
  Node(package='trace_autonomy',executable='depth_obstacles',parameters=[{'use_sim_time':True}],output='screen')])
