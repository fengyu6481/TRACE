import rclpy,time,json,math,pathlib
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from tf2_ros import Buffer,TransformListener
rclpy.init();n=rclpy.create_node('trace_first_navigation')
tf=Buffer();listener=TransformListener(tf,n)
cmd=[];state=[];raw=[];filtered=[]
ss=[n.create_subscription(Twist,'/trace/driver_cmd',lambda m:cmd.append((m.linear.x,m.angular.z)),qos_profile_sensor_data),n.create_subscription(String,'/trace/gate_state',lambda m:state.append(m.data),qos_profile_sensor_data)]
ss.append(n.create_subscription(Twist,'/trace/nav_cmd',lambda m:raw.append((m.linear.x,m.angular.z)),qos_profile_sensor_data))
ss.append(n.create_subscription(Twist,'/trace/cmd_requested',lambda m:filtered.append((m.linear.x,m.angular.z)),qos_profile_sensor_data))
arm=n.create_client(SetBool,'/trace/arm');stop=n.create_client(Trigger,'/trace/stop')
nav=ActionClient(n,NavigateToPose,'/navigate_to_pose')
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
def future(f,timeout=3):
 end=time.monotonic()+timeout
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
 if not f.done():raise RuntimeError('future timeout')
 return f.result()
def call(c,r):
 if not c.wait_for_service(timeout_sec=3):raise RuntimeError('service missing')
 return future(c.call_async(r))
def pose():
 t=tf.lookup_transform('map','base_footprint',rclpy.time.Time())
 p,q=t.transform.translation,t.transform.rotation
 return (p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
out={};handle=None
try:
 ready_until=time.monotonic()+18
 while time.monotonic()<ready_until:
  pump(.1)
  try:
   pose()
   break
  except Exception:
   pass
 origin=pose();out['origin']=origin
 if not nav.wait_for_server(timeout_sec=3):raise RuntimeError('Nav2 server unavailable')
 goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg()
 x=origin[0]+.4*math.cos(origin[2]);y=origin[1]+.4*math.sin(origin[2])
 goal.pose.pose.position.x=x;goal.pose.pose.position.y=y
 goal.pose.pose.orientation.z=math.sin(origin[2]/2);goal.pose.pose.orientation.w=math.cos(origin[2]/2)
 out['target']=[x,y,origin[2]]
 a=call(arm,SetBool.Request(data=True))
 if not a.success:raise RuntimeError(a.message)
 handle=future(nav.send_goal_async(goal));out['accepted']=handle.accepted
 if not handle.accepted:raise RuntimeError('goal rejected')
 f=handle.get_result_async();end=time.monotonic()+25
 while not f.done() and time.monotonic()<end:
  pump(.1)
  p=pose()
  if math.hypot(p[0]-origin[0],p[1]-origin[1])>.7:raise RuntimeError('test envelope exceeded')
 if not f.done():
  future(handle.cancel_goal_async());out['timed_out']=True
 else:out['action_status']=f.result().status
 out['final_pose']=pose();out['distance_to_target']=math.hypot(pose()[0]-x,pose()[1]-y)
 out['raw_commands']=raw[-8:];out['filtered_commands']=filtered[-8:]
 out['nonzero_command_count']=sum(v!=0 or w!=0 for v,w in cmd);out['gate_states']=list(dict.fromkeys(state))[-8:]
 out['tf_cache']=tf.all_frames_as_yaml()
except Exception as e:
 out['error']=str(e)
 if handle and handle.accepted:
  try:future(handle.cancel_goal_async())
  except Exception:pass
finally:
 try:out['stop']=call(stop,Trigger.Request()).success
 except Exception as e:out['stop_error']=str(e)
 pump(.3)
 pathlib.Path('src/trace/data/autonomy_20261113/nav_first.json').write_text(json.dumps(out,indent=2))
 print(json.dumps(out))
 n.destroy_node();rclpy.shutdown()
