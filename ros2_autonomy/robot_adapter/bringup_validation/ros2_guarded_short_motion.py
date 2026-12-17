import rclpy,time,json,math,pathlib
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from ros_robot_controller_msgs.msg import MotorsState
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('trace_short_motion_validation')
out={'test':'ROS2_guarded_forward_then_silence','requested_v':0.04,'requested_seconds':1.5}
poses=[];cmds=[];motors=[];states=[]
ss=[n.create_subscription(Odometry,'/odom',lambda m:poses.append((time.monotonic(),m.pose.pose.position.x,m.pose.pose.position.y)),qos_profile_sensor_data),
 n.create_subscription(Twist,'/trace/driver_cmd',lambda m:cmds.append((time.monotonic(),m.linear.x,m.angular.z)),qos_profile_sensor_data),
 n.create_subscription(MotorsState,'/ros_robot_controller/set_motor',lambda m:motors.append((time.monotonic(),[float(v.rps) for v in m.data])),qos_profile_sensor_data),
 n.create_subscription(String,'/trace/gate_state',lambda m:states.append(m.data),qos_profile_sensor_data)]
pub=n.create_publisher(Twist,'/trace/nav_cmd',1)
arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
def service(c,r):
 if not c.wait_for_service(timeout_sec=3):raise RuntimeError('service unavailable')
 f=c.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 if not f.done():raise RuntimeError('service timeout')
 return f.result()
try:
 pump(4)
 if len(poses)<10:raise RuntimeError('independent odometry not ready')
 origin=poses[-1]
 a=service(arm,SetBool.Request(data=True));out['arm']=dict(success=a.success,message=a.message)
 if not a.success:raise RuntimeError(a.message)
 start=time.monotonic()
 while time.monotonic()-start<1.5:
  if math.hypot(poses[-1][1]-origin[1],poses[-1][2]-origin[2])>.13:raise RuntimeError('motion exceeded test bound')
  msg=Twist();msg.linear.x=.04;pub.publish(msg);pump(.1)
 cutoff=time.monotonic();out['command_cutoff']=cutoff
 pump(.8)
 out['pose_delta']=[poses[-1][1]-origin[1],poses[-1][2]-origin[2]]
 nz=[v for v in cmds if v[1]!=0 or v[2]!=0]
 out['nonzero_driver_count']=len(nz)
 out['motor_nonzero_count']=sum(any(abs(x)>1e-6 for x in v[1]) for v in motors)
 out['last_nonzero_after_cutoff_s']=max([v[0]-cutoff for v in nz],default=None)
 out['final_driver']=cmds[-1][1:] if cmds else None
 out['states']=states[-5:]
except Exception as e:out['error']=str(e)
finally:
 pub.publish(Twist())
 try:out['stop']=service(stop,Trigger.Request()).success
 except Exception as e:out['stop_error']=str(e)
 pump(.25)
 pathlib.Path('src/trace/data/autonomy_20261113/short_motion_v2.json').write_text(json.dumps(out,indent=2));print(json.dumps(out))
 n.destroy_node();rclpy.shutdown()
