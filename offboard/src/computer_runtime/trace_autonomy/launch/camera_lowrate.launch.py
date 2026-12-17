from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
def generate_launch_description():
 return LaunchDescription([SetEnvironmentVariable('DEPTH_CAMERA_TYPE','AstraProPlus'),IncludeLaunchDescription(PythonLaunchDescriptionSource('/home/ubuntu/ros2_ws/src/peripherals/launch/include/astra.launch.py'),launch_arguments={'camera_name':'depth_cam','depth_registration':'true','enable_ir':'false','enable_point_cloud':'false','tf_publish_rate':'0.0','enable_colored_point_cloud':'false','color_fps':'30','depth_fps':'30','color_qos':'SENSOR_DATA','depth_qos':'SENSOR_DATA','color_camera_info_qos':'SENSOR_DATA','depth_camera_info_qos':'SENSOR_DATA'}.items())])
