"""Single-owner ROS2 mission coordinator. No timed blind exploration."""
import os, json, time, math, threading, pathlib, subprocess, signal, uuid, hashlib, copy
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,ActionClient,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import Image,CameraInfo
from std_srvs.srv import SetBool,Trigger,Empty
from nav2_msgs.action import NavigateToPose
from slam_toolbox.srv import SerializePoseGraph
from trace_interfaces.action import RunMission
from tf2_ros import Buffer,TransformListener
from cv_bridge import CvBridge
import message_filters
from .planning import yaw,frontier_candidates,observation_candidates,view_score
from .perception import detect_blocks
from .object_memory import ObjectMemory

ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
RUNTIME=ROOT/'data/autonomy_20261113'

class Mission(Node):
 def __init__(self):
  super().__init__('trace_mission')
  self.io=ReentrantCallbackGroup()
  self.tf=Buffer();self.listener=TransformListener(self.tf,self)
  self.map=None;self.odom=None;self.odom_at=0.;self.amcl=None;self.amcl_at=0.
  self.rgbd=None;self.rgbd_at=0.;self.info=None
  self.lock=threading.Lock();self.busy=False;self.active_nav=None;self.goal=None
  self.bridge=CvBridge();self.map_id='';self.views=0;self.found=set();self.run=None
  self.memory=ObjectMemory(ROOT/'data/trace_events.sqlite3')
  self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose',callback_group=self.io)
  self.arm=self.create_client(SetBool,'/trace/arm',callback_group=self.io)
  self.stop=self.create_client(Trigger,'/trace/stop',callback_group=self.io)
  self.nomotion=self.create_client(Empty,'/request_nomotion_update',callback_group=self.io)
  self.serialize=self.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map',callback_group=self.io)
  q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.create_subscription(OccupancyGrid,'/trace/bounded_map',self.on_map,q)
  self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
  self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.on_amcl,qos_profile_sensor_data)
  self.create_subscription(CameraInfo,'/depth_cam/rgb/camera_info',self.on_info,qos_profile_sensor_data)
  self.rgb=message_filters.Subscriber(self,Image,'/depth_cam/rgb/image_raw',qos_profile=qos_profile_sensor_data)
  self.depth=message_filters.Subscriber(self,Image,'/depth_cam/depth/image_raw',qos_profile=qos_profile_sensor_data)
  self.sync=message_filters.ApproximateTimeSynchronizer([self.rgb,self.depth],queue_size=6,slop=.04)
  self.sync.registerCallback(self.on_rgbd)
  self.server=ActionServer(self,RunMission,'/trace/run_mission',execute_callback=self.execute,
      goal_callback=self.accept,cancel_callback=self.cancel,callback_group=self.io)

 def on_map(self,m):self.map=m
 def on_odom(self,m):self.odom=m;self.odom_at=time.monotonic()
 def on_amcl(self,m):self.amcl=m;self.amcl_at=time.monotonic()
 def on_info(self,m):self.info=m
 def on_rgbd(self,rgb,depth):
  self.rgbd=(rgb,depth);self.rgbd_at=time.monotonic()

 def accept(self,req):
  if req.mode not in ('map_and_inventory','inventory','find') or req.target_color not in ('','red','green','blue'):
   return GoalResponse.REJECT
  if req.mode=='find' and not req.target_color:return GoalResponse.REJECT
  with self.lock:
   if self.busy:return GoalResponse.REJECT
   self.busy=True
  return GoalResponse.ACCEPT

 def cancel(self,goal):
  if self.active_nav:self.active_nav.cancel_goal_async()
  self.stop.call_async(Trigger.Request())
  return CancelResponse.ACCEPT

 def wait(self,f,timeout=5):
  done=threading.Event();f.add_done_callback(lambda _:done.set())
  if not done.wait(timeout):raise RuntimeError('service_or_action_timeout')
  return f.result()

 def call(self,client,req):
  if not client.wait_for_service(timeout_sec=4):raise RuntimeError('service_unavailable')
  return self.wait(client.call_async(req))

 def checkpoint(self):
  if self.goal.is_cancel_requested:raise InterruptedError('cancelled')
  if time.monotonic()>self.deadline:raise TimeoutError('mission_budget_exhausted')

 def pose(self,frame='map'):
  t=self.tf.lookup_transform(frame,'base_footprint',rclpy.time.Time())
  return (t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation))

 def feedback(self,stage,detail=''):
  self.goal.publish_feedback(RunMission.Feedback(stage=stage,completed_views=self.views,confirmed_objects=len(self.found),detail=detail))
  self.memory.event(self.map_id,stage,dict(detail=detail,run=str(self.run)))

 def stopped(self):
  if self.odom is None or time.monotonic()-self.odom_at>.5:return False
  v=self.odom.twist.twist
  return math.hypot(v.linear.x,v.linear.y)<.012 and abs(v.angular.z)<.035

 def disarm(self):
  self.call(self.stop,Trigger.Request())
  end=time.monotonic()+3;stable=None
  while time.monotonic()<end:
   if self.stopped():
    if stable is None:stable=time.monotonic()
    if time.monotonic()-stable>.5:return
   else:stable=None
   time.sleep(.05)
  raise RuntimeError('stationary_check_failed')

 def navigate(self,view,timeout=60):
  self.checkpoint()
  self.feedback('navigating',json.dumps(list(view)))
  if not self.nav.wait_for_server(timeout_sec=5):raise RuntimeError('Nav2_unavailable')
  a=self.call(self.arm,SetBool.Request(data=True))
  if not a.success:raise RuntimeError('arm_failed:'+a.message)
  req=NavigateToPose.Goal();req.pose.header.frame_id='map';req.pose.header.stamp=self.get_clock().now().to_msg()
  req.pose.pose.position.x,req.pose.pose.position.y=float(view[0]),float(view[1])
  req.pose.pose.orientation.z=math.sin(view[2]/2);req.pose.pose.orientation.w=math.cos(view[2]/2)
  try:
   self.active_nav=self.wait(self.nav.send_goal_async(req))
   if not self.active_nav.accepted:return False
   f=self.active_nav.get_result_async();end=time.monotonic()+timeout
   while not f.done() and time.monotonic()<end:
    self.checkpoint();time.sleep(.1)
   if not f.done():
    self.wait(self.active_nav.cancel_goal_async())
    return False
   ok=f.result().status==4
   p=self.pose()
   angle=abs(math.atan2(math.sin(p[2]-view[2]),math.cos(p[2]-view[2])))
   return ok and math.hypot(p[0]-view[0],p[1]-view[1])<=.16 and angle<=.18
  finally:
   if self.active_nav:
    # Cancel only this coordinator's goal.
    try:self.wait(self.active_nav.cancel_goal_async(),3)
    except Exception:pass
   self.active_nav=None
   self.disarm()

 def freeze_map(self,exploration_status):
  self.feedback('saving_map',exploration_status)
  self.disarm()
  self.map_id=uuid.uuid4().hex
  dest=ROOT/'data/maps'/self.map_id;dest.mkdir(parents=True)
  pose=self.pose()
  raw_result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(dest/'raw_map'),'-t','/map','--ros-args','-p','save_map_timeout:=10.0'],
     stdout=open(dest/'save_raw_map.log','w'),stderr=subprocess.STDOUT,timeout=20)
  if raw_result.returncode or not (dest/'raw_map.yaml').exists():raise RuntimeError('save_raw_grid_failed')
  result=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(dest/'map'),'-t','/trace/bounded_map','--ros-args','-p','save_map_timeout:=10.0'],
     stdout=open(dest/'save_map.log','w'),stderr=subprocess.STDOUT,timeout=20)
  if result.returncode or not (dest/'map.yaml').exists():raise RuntimeError('save_grid_failed')
  req=SerializePoseGraph.Request();req.filename=str(dest/'posegraph')
  ser=self.call(self.serialize,req)
  if ser.result!=0:raise RuntimeError('serialize_posegraph_failed:'+str(ser.result))
  manifest=dict(map_id=self.map_id,map_yaml=str(dest/'map.yaml'),raw_map_yaml=str(dest/'raw_map.yaml'),final_pose=pose,exploration_status=exploration_status,
    region=json.loads((ROOT/'autonomy_region.json').read_text()),image_sha256=hashlib.sha256((dest/'map.pgm').read_bytes()).hexdigest(),
    coordinate_quality='estimated_vendor_extrinsics; independent calibration pending')
  path=dest/'manifest.json';path.write_text(json.dumps(manifest,indent=2))
  # Stop SLAM before AMCL becomes the sole map->odom publisher.
  launch_pid=int((RUNTIME/'mapping.pid').read_text())
  os.killpg(launch_pid,signal.SIGINT)
  for _ in range(80):
   try:
    if pathlib.Path('/proc/'+str(launch_pid)+'/stat').read_text().split()[2]=='Z':break
    os.kill(launch_pid,0)
   except (ProcessLookupError,FileNotFoundError):break
   time.sleep(.1)
  else:raise RuntimeError('SLAM_did_not_stop')
  log=open(dest/'localization.log','a')
  p=subprocess.Popen(['ros2','launch','trace_autonomy','localization.launch.py','manifest:='+str(path)],
     stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  (RUNTIME/'localization.pid').write_text(str(p.pid))
  (ROOT/'data/current_map.json').write_text(json.dumps(manifest,indent=2))
  self.feedback('localizing')
  self.amcl=None;stable=None;next_update=0.;end=time.monotonic()+50
  while time.monotonic()<end:
   self.checkpoint()
   if time.monotonic()>next_update and self.nomotion.service_is_ready():
    self.nomotion.call_async(Empty.Request());next_update=time.monotonic()+.5
   good=False
   if self.amcl and time.monotonic()-self.amcl_at<1:
    c=self.amcl.pose.covariance
    good=c[0]<=.0225 and c[7]<=.0225 and c[35]<=.030462
   if good:
    if stable is None:stable=time.monotonic()
    if time.monotonic()-stable>=3:
     self.feedback('localized');return
   else:stable=None
   time.sleep(.1)
  raise RuntimeError('AMCL_not_stable')

 def explore(self):
  self.feedback('exploring')
  visited=[];failures=0;empty_since=None;end=min(self.deadline-70,time.monotonic()+600)
  while time.monotonic()<end:
   self.checkpoint()
   if self.map is None:time.sleep(.2);continue
   candidates=frontier_candidates(self.map,self.pose(),visited)
   if not candidates:
    if empty_since is None:empty_since=time.monotonic()
    if time.monotonic()-empty_since>=30:
     return 'frontiers_exhausted' if failures==0 else 'partial_unreachable_frontiers'
    time.sleep(.5);continue
   empty_since=None;target=candidates[0];visited.append(target)
   if not self.navigate(target):failures+=1
  return 'partial_exploration_timeout'

 def observe(self):
  self.disarm()
  self.feedback('observing')
  samples={c:[] for c in ('red','green','blue')}
  last_stamp=None;valid_stamps=[]
  for index in range(3):
   self.checkpoint()
   time.sleep(.55)
   pair=self.rgbd;info=self.info
   if pair is None or info is None or time.monotonic()-self.rgbd_at>.5:continue
   rgb,dep=pair;stamp=rgb.header.stamp.sec+rgb.header.stamp.nanosec*1e-9
   if stamp==last_stamp:continue
   last_stamp=stamp
   if rgb.header.frame_id!=dep.header.frame_id or rgb.header.frame_id!=info.header.frame_id:continue
   if rgb.width!=dep.width or rgb.height!=dep.height:continue
   if not self.stopped():continue
   now=self.get_clock().now().nanoseconds*1e-9
   if abs(now-stamp)>.5:continue
   try:
    t=self.tf.lookup_transform('map',rgb.header.frame_id,rclpy.time.Time.from_msg(rgb.header.stamp))
    bgr=self.bridge.imgmsg_to_cv2(rgb,'bgr8');d=self.bridge.imgmsg_to_cv2(dep,'passthrough')
    if dep.encoding=='16UC1':depth=d.astype(np.float32)*.001
    elif dep.encoding=='32FC1':depth=d.astype(np.float32)
    else:continue
    detections=detect_blocks(bgr,depth,info,t)
    packet_id=uuid.uuid4().hex
    packet=self.run/'packets'/packet_id;packet.mkdir(parents=True)
    cv2.imwrite(str(packet/'rgb.jpg'),bgr);np.savez_compressed(packet/'depth.npz',depth=depth)
    q=t.transform.rotation;p=t.transform.translation
    meta=dict(event_id=packet_id,stamp=stamp,map_id=self.map_id,robot_pose=self.pose(),intrinsics=list(info.k),distortion=list(info.d),
       camera_to_map=dict(translation=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w]),detections=detections,
       rgb=str(packet/'rgb.jpg'),depth=str(packet/'depth.npz'))
    (packet/'packet.json').write_text(json.dumps(meta,indent=2))
    self.memory.event(self.map_id,'observation_packet',meta)
    valid_stamps.append(stamp)
    for detection in detections:
     detection.update(packet_id=packet_id,stamp=stamp,evidence=str(packet))
     samples[detection['color']].append(detection)
   except Exception as e:self.memory.event(self.map_id,'observation_rejected',dict(reason=str(e)))
  if len(valid_stamps)<3 or valid_stamps[-1]-valid_stamps[0]<1.0:
   self.memory.event(self.map_id,'observation_window_incomplete',dict(valid_frames=len(valid_stamps)))
   return False
  for color,entries in samples.items():
   confirmed=self.memory.confirm(self.map_id,color,entries,'estimated; camera mount and coordinate accuracy not independently validated')
   if confirmed:self.found.add(color)
  self.views+=1
  return True

 def inventory(self,target):
  self.feedback('inventory',target or 'all_colors')
  candidates=observation_candidates(self.map,self.pose())
  seen=set();failed=[];visited=[];old=self.memory.latest(self.map_id,target) if target else None
  while candidates:
   self.checkpoint()
   p=self.pose()
   ranked=[]
   for view in candidates:
    gain,cells=view_score(self.map,view,seen)
    if gain<8:continue
    score=gain/(1.+2*math.hypot(view[0]-p[0],view[1]-p[1]))
    if old and len(visited)<3:
     score/=1+math.hypot(view[0]-old['x'],view[1]-old['y'])
    ranked.append((score,view,cells))
   if not ranked:break
   _,view,cells=max(ranked,key=lambda t:t[0])
   candidates.remove(view);visited.append(view)
   # Reached views count toward visibility only after valid capture.
   if self.navigate(view):
    before=self.views;self.observe()
    if self.views>before:seen|=cells
    if target in self.found:return 'found'
    if not target and len(self.found)==3:return 'inventory_complete'
   else:failed.append(view)
  return 'partial_unreachable_views' if failed else 'not_found_in_observed_region'

 def execute(self,goal):
  self.goal=goal;self.views=0;self.found=set()
  self.run=ROOT/'data/missions'/uuid.uuid4().hex;self.run.mkdir(parents=True)
  budget=float(goal.request.timeout_sec)
  if budget<=0:budget=1200 if goal.request.mode=='map_and_inventory' else (300 if goal.request.mode=='find' else 600)
  self.deadline=time.monotonic()+budget
  status='failed';detail='';terminal='abort'
  try:
   self.feedback('preparing')
   end=time.monotonic()+20
   while time.monotonic()<end:
    self.checkpoint()
    try:
     self.pose()
     if self.map is not None and self.odom is not None:break
    except Exception:pass
    time.sleep(.1)
   if self.map is None:raise RuntimeError('map_not_ready')
   self.disarm()
   if goal.request.mode=='map_and_inventory':
    if (ROOT/'data/current_map.json').exists():raise RuntimeError('existing_frozen_map; restart mapping explicitly before a new mapping mission')
    exploration=self.explore()
    self.freeze_map(exploration)
   else:
    manifest=json.loads((ROOT/'data/current_map.json').read_text())
    self.map_id=manifest['map_id']
    if self.amcl is None or time.monotonic()-self.amcl_at>1:raise RuntimeError('AMCL_not_running')
   self.observe()
   if goal.request.target_color in self.found:status='found'
   elif len(self.found)==3:status='inventory_complete'
   else:status=self.inventory(goal.request.target_color)
   terminal='succeed'
  except InterruptedError as e:status='cancelled';detail=str(e);terminal='canceled'
  except TimeoutError as e:status='partial_timeout';detail=str(e);terminal='abort'
  except Exception as e:status='failed';detail=str(e);terminal='abort'
  finally:
   if self.active_nav:
    try:self.wait(self.active_nav.cancel_goal_async(),3)
    except Exception:pass
   try:self.disarm()
   except Exception as e:detail+=';stop_check:'+str(e);status='failed';terminal='abort'
   result=dict(status=status,map_id=self.map_id,views=self.views,colors=sorted(self.found),detail=detail)
   (self.run/'result.json').write_text(json.dumps(result,indent=2))
   self.memory.event(self.map_id,'mission_result',result)
   with self.lock:self.busy=False
  getattr(goal,terminal)()
  return RunMission.Result(status=status,map_id=self.map_id,evidence_path=str(self.run),detail=detail)

def main():
 rclpy.init();n=Mission();ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n)
 try:ex.spin()
 finally:
  n.stop.call_async(Trigger.Request());ex.shutdown();n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
