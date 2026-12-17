import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
def generate_launch_description():
 root='/home/ubuntu/ros2_ws/src'
 def inc(path,args=None):
  return IncludeLaunchDescription(PythonLaunchDescriptionSource(root+'/'+path),launch_arguments=(args or {}).items())
 return LaunchDescription([
  SetEnvironmentVariable('need_compile','False'),SetEnvironmentVariable('MACHINE_TYPE','JetAuto'),SetEnvironmentVariable('LIDAR_TYPE','A1'),SetEnvironmentVariable('DEPTH_CAMERA_TYPE','AstraProPlus'),
  inc('simulations/jetauto_description/launch/robot_description.launch.py',{'use_gui':'false','use_rviz':'false','use_sim_time':'false'}),
  inc('peripherals/launch/lidar.launch.py'),
  Node(package='rf2o_laser_odometry',executable='rf2o_laser_odometry_node',parameters=[{'laser_scan_topic':'/scan_raw','odom_topic':'/odom_rf2o','publish_tf':False,'base_frame_id':'base_footprint','odom_frame_id':'odom','freq':10.0,'init_pose_from_topic':''}],output='screen')
 ])
