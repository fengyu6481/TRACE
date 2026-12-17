from setuptools import setup
from glob import glob
setup(name='trace_autonomy', version='0.1.0', packages=['trace_autonomy'],
 data_files=[('share/ament_index/resource_index/packages',['resource/trace_autonomy']),('share/trace_autonomy',['package.xml']),('share/trace_autonomy/launch',glob('launch/*.py')),('share/trace_autonomy/config',glob('config/*'))],
 install_requires=['setuptools'], zip_safe=True, maintainer='Dong Zhuo', maintainer_email='student@example.com', description='Bounded autonomy', license='MIT',
 entry_points={'console_scripts':['velocity_gate = trace_autonomy.velocity_gate:main',
            'scan_points = trace_autonomy.scan_points:main',
            'scan_sync = trace_autonomy.scan_sync:main',
            'offboard_bridge = trace_autonomy.offboard_bridge:main',
            'image_processing = trace_autonomy.image_processing:main',
            'laser_odom_guard = trace_autonomy.laser_odom_guard:main','bounded_map = trace_autonomy.bounded_map:main','depth_obstacles = trace_autonomy.depth_obstacles:main','mission = trace_autonomy.mission:main','sensor_rate = trace_autonomy.sensor_rate:main']})
