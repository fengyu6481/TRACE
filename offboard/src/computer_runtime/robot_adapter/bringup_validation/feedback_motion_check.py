#!/usr/bin/env python3
import pathlib,time,json,math,rclpy,numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');OUT=pathlib.Path((ROOT/'data/active_runtime.txt').read_text())
rclpy.init();n=Node('trace_feedback_motion_check');odom=None;received=0.;gate=None;rows=[];commands=[]
q=qos_profile_sensor_data
pub=n.create_publisher(Twist,'/trace/cmd_requested',1)
arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
def on_odom(m):
 global odom,received
 p=m.pose.pose.position;q=m.pose.pose.orientation
 odom=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)));received=time.monotonic()
 rows.append([time.time(),*odom,m.twist.twist.linear.x,m.twist.twist.angular.z])
def on_gate(m):
 global gate
 gate=json.loads(m.data)
subs=[n.create_subscription(Odometry,'/odom',on_odom,q),n.create_subscription(String,'/trace/gate_state',on_gate,q),n.create_subscription(Twist,'/trace/driver_cmd',lambda m:commands.append([time.time(),m.linear.x,m.angular.z]),q)]
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.015)
def call(client,req):
 if not client.wait_for_service(timeout_sec=5):raise RuntimeError('service unavailable')
 f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
 if f.result() is None or not f.result().success:raise RuntimeError(str(f.result()))
 return f.result()
def diff(a,b):return math.atan2(math.sin(a-b),math.cos(a-b))
def halt():
 pub.publish(Twist());call(stop,Trigger.Request());pump(1.)
def run(kind,origin,target):
 result=call(arm,SetBool.Request(data=True));start=time.monotonic();initial=len(rows)
 while time.monotonic()-start<15:
  pump(.035)
  if time.monotonic()-received>.25:raise RuntimeError('odom stale')
  if (ROOT/'data/localization_fault.json').exists():raise RuntimeError('localization fault')
  if math.hypot(odom[0]-origin[0],odom[1]-origin[1])>.25:raise RuntimeError('motion envelope')
  msg=Twist()
  if kind=='forward':
   distance=(odom[0]-origin[0])*math.cos(origin[2])+(odom[1]-origin[1])*math.sin(origin[2])
   if distance>=target:break
   msg.linear.x=.04;msg.angular.z=max(-.06,min(.06,1.2*diff(origin[2],odom[2])))
  else:
   error=diff(target,odom[2])
   if abs(error)<.025:break
   msg.angular.z=math.copysign(min(.12,max(.04,abs(error)*.8)),error)
  pub.publish(msg)
 else:raise RuntimeError('feedback test timeout '+kind)
 halt();return dict(kind=kind,target=target,pose=odom,samples=len(rows)-initial)
result={}
try:
 end=time.monotonic()+15
 while odom is None and time.monotonic()<end:pump(.1)
 if odom is None:raise RuntimeError('no odom')
 origin=odom;result['origin']=origin
 result['forward']=run('forward',origin,.12)
 anchor=odom
 result['turn']=run('turn',anchor,origin[2]+.16)
 result['return_heading']=run('turn',anchor,origin[2])
 result['passed']=True
except Exception as e:result.update(passed=False,error=str(e))
finally:
 try:halt();result['stop']=True
 except Exception as e:result['stop_error']=str(e)
 result.update(final_pose=odom,gate=gate,rows=rows,driver_commands=commands)
 (OUT/'feedback_motion.json').write_text(json.dumps(result,indent=2))
 print(json.dumps({k:v for k,v in result.items() if k not in ('rows','driver_commands')}),flush=True)
 n.destroy_node();rclpy.try_shutdown()
