#!/usr/bin/env python3
import rclpy,time,json,math,pathlib
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from tf2_ros import Buffer,TransformListener
rclpy.init();n=rclpy.create_node('trace_offboard_short_navigation',parameter_overrides=[Parameter('use_sim_time',value=True)]);tf=Buffer();tl=TransformListener(tf,n);poses=[];gate=[];commands=[];received=0.
def odom(m):
 global received
 q=m.pose.pose.orientation;p=m.pose.pose.position;poses.append([time.time(),p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]);received=time.monotonic()
subs=[n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),n.create_subscription(String,'/trace/gate_state',lambda m:gate.append(json.loads(m.data)),qos_profile_sensor_data),n.create_subscription(Twist,'/trace/cmd_requested',lambda m:commands.append([time.time(),m.linear.x,m.angular.z]),qos_profile_sensor_data)]
arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop');nav=ActionClient(n,NavigateToPose,'/navigate_to_pose')
def pump(t):
 e=time.monotonic()+t
 while time.monotonic()<e:rclpy.spin_once(n,timeout_sec=.01)
def fut(f,timeout=5):
 e=time.monotonic()+timeout
 while not f.done() and time.monotonic()<e:pump(.02)
 if not f.done():raise RuntimeError('future_timeout')
 return f.result()
def call(c,r):
 if not c.wait_for_service(timeout_sec=4):raise RuntimeError('service_missing')
 return fut(c.call_async(r))
def pose():
 t=tf.lookup_transform('map','base_footprint',rclpy.time.Time());q=t.transform.rotation;p=t.transform.translation
 return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
out={};h=None
try:
 pump(3);origin=pose();out['origin']=origin
 if time.monotonic()-received>.4:raise RuntimeError('odometry_stale_preflight')
 if not nav.wait_for_server(timeout_sec=5):raise RuntimeError('Nav2_missing')
 target=[origin[0]+.35*math.cos(origin[2]),origin[1]+.35*math.sin(origin[2]),origin[2]];out['target']=target
 g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=target[0];g.pose.pose.position.y=target[1];g.pose.pose.orientation.z=math.sin(target[2]/2);g.pose.pose.orientation.w=math.cos(target[2]/2)
 a=call(arm,SetBool.Request(data=True));out['arm']=dict(success=a.success,message=a.message)
 if not a.success:raise RuntimeError('arm_rejected:'+a.message)
 h=fut(nav.send_goal_async(g));out['accepted']=h.accepted
 if not h.accepted:raise RuntimeError('goal_rejected')
 f=h.get_result_async();end=time.monotonic()+35
 while not f.done() and time.monotonic()<end:
  pump(.04);p=pose()
  if time.monotonic()-received>.5:raise RuntimeError('odometry_stale')
  if math.hypot(p[0]-origin[0],p[1]-origin[1])>.6:raise RuntimeError('test_envelope')
  if pathlib.Path('data/localization_fault.json').exists():raise RuntimeError('localization_fault')
  if gate and not gate[-1]['armed'] and gate[-1]['reason']!='disarmed':raise RuntimeError('gate_stopped:'+gate[-1]['reason'])
 if not f.done():raise TimeoutError('navigation_timeout')
 out['action_status']=f.result().status;out['final_pose']=pose();out['position_error']=math.hypot(out['final_pose'][0]-target[0],out['final_pose'][1]-target[1]);out['passed']=out['action_status']==4 and out['position_error']<=.16
except Exception as e:out.update(passed=False,error=str(e))
finally:
 if h and h.accepted:
  try:fut(h.cancel_goal_async(),3)
  except Exception:pass
 try:
  s=call(stop,Trigger.Request());out['stop']=dict(success=s.success,message=s.message)
 except Exception as e:out['stop_error']=str(e)
 pump(1.5);out.update(poses=poses,commands=commands,gate=gate[-8:]);pathlib.Path('data/offboard_runtime/short_navigation.json').write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items() if k not in ('poses','commands')}),flush=True);n.destroy_node();rclpy.try_shutdown()
