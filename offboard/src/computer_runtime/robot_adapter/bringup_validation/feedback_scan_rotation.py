#!/usr/bin/env python3
"""Feedback rotation through normal collision monitor and gate; no timed motion."""
import rclpy,time,math,pathlib,json,sys
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');outdir=pathlib.Path((root/'data/active_runtime.txt').read_text().strip())
rclpy.init();n=rclpy.create_node('trace_scan_rotation');pose=None;received=0.;state={};rows=[];commands=[];unwrapped=0.;lastyaw=None
pub=n.create_publisher(Twist,'/trace/nav_cmd',1);arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
def odom(m):
 global pose,received,unwrapped,lastyaw
 p=m.pose.pose.position;q=m.pose.pose.orientation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 if lastyaw is not None:unwrapped+=math.atan2(math.sin(a-lastyaw),math.cos(a-lastyaw))
 lastyaw=a;pose=(p.x,p.y,a);received=time.monotonic();rows.append([time.time(),*pose,unwrapped])
def gate(m):
 global state
 state=json.loads(m.data)
subs=[n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data),n.create_subscription(String,'/trace/gate_state',gate,qos_profile_sensor_data),n.create_subscription(Twist,'/trace/driver_cmd',lambda m:commands.append([time.time(),m.linear.x,m.angular.z]),qos_profile_sensor_data)]
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
def call(c,r):
 if not c.wait_for_service(timeout_sec=3):raise RuntimeError('service missing')
 f=c.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 if f.result() is None or not f.result().success:raise RuntimeError(str(f.result()))
 return f.result().message
result={};target=float(sys.argv[1]) if len(sys.argv)>1 else .4
try:
 wait_pose=time.monotonic()+15
 while pose is None and time.monotonic()<wait_pose:pump(.1)
 if pose is None:raise RuntimeError('no pose')
 ready_end=time.monotonic()+30;stable=None
 while time.monotonic()<ready_end:
  pump(.1)
  health=json.loads((root/'data/odom_guard_state.json').read_text())
  if health.get('ready') and time.time()-health.get('last_good',0)<.45:
   if stable is None:stable=time.monotonic()
   if time.monotonic()-stable>=2:break
  else:stable=None
 else:raise RuntimeError('localization did not stabilize: '+str(health))
 origin=pose;startangle=unwrapped;result.update(origin=origin,target=target)
 result['arm']=call(arm,SetBool.Request(data=True));state={};end=time.monotonic()+abs(target)/.06+15
 lastmove=time.monotonic();progress=unwrapped
 while time.monotonic()<end:
  pump(.04)
  if time.monotonic()-received>.5:raise RuntimeError('odometry stale')
  if (root/'data/localization_fault.json').exists():raise RuntimeError('localization fault')
  if math.hypot(pose[0]-origin[0],pose[1]-origin[1])>.12:raise RuntimeError('rotation drift envelope exceeded')
  if state and not state.get('armed') and state.get('last_fault'):raise RuntimeError('gate disarmed '+str(state))
  error=target-(unwrapped-startangle)
  if abs(error)<.03:result['passed']=True;break
  msg=Twist();msg.angular.z=math.copysign(min(.12,max(.045,abs(error)*.6)),error);pub.publish(msg)
  if abs(unwrapped-progress)>.015:progress=unwrapped;lastmove=time.monotonic()
  if time.monotonic()-lastmove>5:raise RuntimeError('rotation blocked; '+str(state))
 else:raise RuntimeError('rotation timeout')
except Exception as e:result.update(passed=False,error=str(e))
finally:
 pub.publish(Twist())
 try:result['stop']=call(stop,Trigger.Request())
 except Exception as e:result['stop_error']=str(e)
 pump(1);result.update(final_pose=pose,rotation=unwrapped,gate=state,rows=rows,driver_commands=commands)
 path=outdir/('rotation_'+str(time.time_ns())+'.json');path.write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k not in ('rows','driver_commands')}),flush=True)
 n.destroy_node();rclpy.try_shutdown()
