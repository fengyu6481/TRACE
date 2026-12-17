"""Vehicle-side evidence only: no publishers, no arming, no velocity commands."""
import collections,json,pathlib,sys,time,os
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String, UInt16
from sensor_msgs.msg import Imu,LaserScan
from ros_robot_controller_msgs.msg import MotorsState

root=pathlib.Path(sys.argv[1]);rclpy.init();n=rclpy.create_node('baseline_robot_evidence')
output=open(root/'driver_evidence.jsonl','a',buffering=1);last={};counts=collections.Counter()
def receive(topic,m):
    now=time.time();counts[topic]+=1
    if isinstance(m,Twist):data={'linear_x':m.linear.x,'linear_y':m.linear.y,'angular_z':m.angular.z}
    elif isinstance(m,MotorsState):data={'motor_rps':[[v.id,v.rps] for v in m.data]}
    elif isinstance(m,String):data=json.loads(m.data)
    elif isinstance(m,UInt16):data={'millivolts':m.data}
    elif isinstance(m,LaserScan):data={'age':now-m.header.stamp.sec-m.header.stamp.nanosec*1e-9,'valid':sum(1 for v in m.ranges if m.range_min<=v<=m.range_max)}
    else:data={'angular_velocity':[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]}
    last[topic]={'time':now,**data}
    output.write(json.dumps({'topic':topic,**last[topic]})+'\n')
spec=[('/trace/driver_cmd',Twist),('/trace/cmd_requested',Twist),('/ros_robot_controller/set_motor',MotorsState),('/trace/gate_state',String),('/ros_robot_controller/battery',UInt16),('/ros_robot_controller/imu_raw',Imu),('/scan_raw',LaserScan)]
subs=[n.create_subscription(t,k,lambda m,k=k:receive(k,m),qos_profile_sensor_data) for k,t in spec]
def health():
    temps={str(p.parent):p.read_text().strip() for p in pathlib.Path('/sys/class/thermal').glob('thermal_zone*/temp')}
    d={'stamp':time.time(),'counts':dict(counts),'last':last,'loadavg':os.getloadavg(),'temperature_millidegrees':temps}
    p=root/'robot_health.tmp';p.write_text(json.dumps(d));p.replace(root/'robot_health.json')
n.create_timer(1.,health)
try:rclpy.spin(n)
finally:health();output.close();n.destroy_node();rclpy.try_shutdown()
