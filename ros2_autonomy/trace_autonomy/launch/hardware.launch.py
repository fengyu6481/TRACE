import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    root = '/home/ubuntu/ros2_ws/src'
    share = get_package_share_directory('trace_autonomy')
    def inc(path, args=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(root+'/'+path), launch_arguments=(args or {}).items())
    return LaunchDescription([
        SetEnvironmentVariable('need_compile','False'),
        SetEnvironmentVariable('MACHINE_TYPE','JetAuto'),
        SetEnvironmentVariable('LIDAR_TYPE','A1'),
        SetEnvironmentVariable('DEPTH_CAMERA_TYPE','AstraProPlus'),
        inc('simulations/jetauto_description/launch/robot_description.launch.py',
            {'use_gui':'false','use_rviz':'false','use_sim_time':'false'}),
        Node(package='ros_robot_controller', executable='ros_robot_controller', output='screen',
             parameters=[{'imu_frame':'imu_link','motor_command_timeout':0.3}]),
        Node(package='controller', executable='odom_publisher',output='screen',
             parameters=[root+'/driver/controller/config/calibrate_params.yaml',
                         {'base_frame_id':'base_footprint','odom_frame_id':'odom','pub_odom_topic':True,'command_timeout':0.3}],
             remappings=[('controller/cmd_vel','/trace/driver_cmd'),('cmd_vel','/trace/unused_cmd')]),
        inc('peripherals/launch/lidar.launch.py'),
        inc('peripherals/launch/imu_filter.launch.py'),
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',output='screen',
             parameters=[{'laser_scan_topic':'/scan_raw','odom_topic':'/odom_rf2o','publish_tf':False,
                          'base_frame_id':'base_footprint','odom_frame_id':'odom','freq':10.0,
                          'init_pose_from_topic':''}]),
        Node(package='robot_localization', executable='ekf_node',name='trace_ekf',output='screen',
             parameters=[share+'/config/ekf.yaml'], remappings=[('odometry/filtered','/odom')]),
        inc('peripherals/launch/include/astra.launch.py',
            {'camera_name':'depth_cam','depth_registration':'true','enable_ir':'false',
             'enable_point_cloud':'false','tf_publish_rate':'0.0','enable_colored_point_cloud':'false',
             'color_fps':'30','depth_fps':'30'}),
        Node(package='trace_autonomy',executable='velocity_gate', output='screen'),
        Node(package='trace_autonomy',executable='depth_obstacles', output='screen')
    ])
