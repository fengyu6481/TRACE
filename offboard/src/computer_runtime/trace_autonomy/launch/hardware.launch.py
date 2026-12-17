import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    root = '/home/ubuntu/ros2_ws/src'
    share = get_package_share_directory('trace_autonomy')
    def inc(path, args=None):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(root+'/'+path), launch_arguments=(args or {}).items())
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value="0.0") for k in ("origin_x","origin_y","origin_yaw")],
        *[SetEnvironmentVariable(k,"1") for k in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS")],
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
        Node(package='trace_autonomy',executable='scan_points',output='screen'),
        Node(package='trace_autonomy',executable='scan_sync',output='screen'),
        Node(package='rtabmap_odom',executable='icp_odometry',name='trace_icp',output='screen',
             parameters=[share+'/config/icp.yaml'],
             remappings=[('scan_cloud','/trace/laser/points'),('scan','/trace/unused_scan'),('odom','/trace/icp/odom')]),
        Node(package='trace_autonomy',executable='laser_odom_guard',output='screen',parameters=[{k:ParameterValue(LaunchConfiguration(k),value_type=float) for k in ('origin_x','origin_y','origin_yaw')}]),
        inc('peripherals/launch/include/astra.launch.py',
            {'camera_name':'depth_cam','depth_registration':'true','enable_ir':'false',
             'enable_point_cloud':'false','tf_publish_rate':'0.0','enable_colored_point_cloud':'false',
             'color_fps':'30','depth_fps':'30','color_qos':'SENSOR_DATA','depth_qos':'SENSOR_DATA','color_camera_info_qos':'SENSOR_DATA','depth_camera_info_qos':'SENSOR_DATA'}),
        Node(package='trace_autonomy',executable='velocity_gate', output='screen'),
        Node(package='trace_autonomy',executable='sensor_rate', output='screen'),
        Node(package='trace_autonomy',executable='depth_obstacles', output='screen')
    ])
