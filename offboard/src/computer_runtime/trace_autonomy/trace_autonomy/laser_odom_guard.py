"""Validate actual scan odometry; null, stale or impossible pose latches stop."""
import json,math,pathlib,time,copy,os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .planning import yaw
ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
FAULT=ROOT/'data/localization_fault.json'
def motion_fault(previous,current):
 dt=current[0]-previous[0]
 if dt<=0:return 'nonmonotonic_odometry'
 if dt>1.0:return 'odometry_gap'
 distance=math.hypot(current[1]-previous[1],current[2]-previous[2])
 angle=abs(math.atan2(math.sin(current[3]-previous[3]),math.cos(current[3]-previous[3])))
 if distance>.04+.18*dt:return 'odometry_translation_jump'
 if angle>.06+.36*dt:return 'odometry_rotation_jump'
 return None
class LaserOdomGuard(Node):
 def __init__(self):
  super().__init__('trace_laser_odom_guard');self.previous=None;self.last_good=0.;self.ready_since=None;self.count=0
  self.declare_parameter('input_topic','/trace/icp/odom')
  self.declare_parameter('publish_transform',True)
  self.declare_parameter('origin_x',0.);self.declare_parameter('origin_y',0.);self.declare_parameter('origin_yaw',0.)
  self.anchor=[self.get_parameter(k).value for k in ('origin_x','origin_y','origin_yaw')]
  self.broadcaster=TransformBroadcaster(self)
  self.odom_pub=self.create_publisher(Odometry,'/odom',10)
  q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
  self.pub=self.create_publisher(Odometry,'/trace/odom_checked',q)
  self.create_subscription(Odometry,self.get_parameter('input_topic').value,self.receive,q)
  self.create_timer(.1,self.health)
 def latch(self,reason,current=None):
  if not FAULT.exists():
   FAULT.write_text(json.dumps(dict(reason=reason,previous=self.previous,current=current,requires_reinitialization=True),indent=2))
   self.get_logger().error('Localization fault latched: '+reason)
 def health(self):
  now=self.get_clock().now().nanoseconds*1e-9
  if self.previous and now-self.last_good>.5:self.ready_since=None;self.count=0
  state=dict(stamp=now,last_good=self.last_good,ready=bool(self.ready_since and now-self.ready_since>=2 and self.count>=15 and not FAULT.exists()),valid_count=self.count,source=self.get_parameter('input_topic').value)
  tmp=ROOT/'data/odom_guard_state.tmp';tmp.write_text(json.dumps(state));tmp.replace(ROOT/'data/odom_guard_state.json')
 def receive(self,m):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  p=m.pose.pose.position;q=m.pose.pose.orientation;current=(stamp,p.x,p.y,yaw(q))
  if FAULT.exists():return
  norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
  cov=[m.pose.covariance[i] for i in (0,7,35)]
  valid=all(math.isfinite(v) and 0<=v<.25 for v in cov) and abs(norm-1)<.01 and all(math.isfinite(v) for v in current)
  if not valid:
   self.ready_since=None;self.count=0
   return
  now=self.get_clock().now().nanoseconds*1e-9
  reason='stale_odometry' if abs(now-stamp)>.5 else motion_fault(self.previous,current) if self.previous else None
  if reason in ('stale_odometry','odometry_gap'):
   self.ready_since=None;self.count=0
   if reason=='stale_odometry':return
   dt=current[0]-self.previous[0]
   distance=math.hypot(current[1]-self.previous[1],current[2]-self.previous[2])
   angle=abs(math.atan2(math.sin(current[3]-self.previous[3]),math.cos(current[3]-self.previous[3])))
   if distance>.04+.18*min(dt,1.) or angle>.06+.36*min(dt,1.):self.latch('odometry_reacquisition_jump',current);return
  elif reason:self.latch(reason,current);return
  self.previous=current;self.last_good=stamp;self.count+=1
  if self.ready_since is None:self.ready_since=now
  out=copy.deepcopy(m)
  for index in (0,7):out.pose.covariance[index]=max(.0025,out.pose.covariance[index])
  out.pose.covariance[35]=max(.007615,out.pose.covariance[35])
  ax,ay,aa=self.anchor;px,py=current[1:3]
  out.header.frame_id='odom';out.child_frame_id='base_footprint'
  out.pose.pose.position.x=ax+math.cos(aa)*px-math.sin(aa)*py
  out.pose.pose.position.y=ay+math.sin(aa)*px+math.cos(aa)*py
  angle=aa+current[3];out.pose.pose.orientation.z=math.sin(angle/2);out.pose.pose.orientation.w=math.cos(angle/2)
  transform=TransformStamped();transform.header=out.header;transform.child_frame_id=out.child_frame_id
  transform.transform.translation.x=out.pose.pose.position.x;transform.transform.translation.y=out.pose.pose.position.y
  transform.transform.rotation=out.pose.pose.orientation
  if self.get_parameter('publish_transform').value:self.broadcaster.sendTransform(transform)
  self.pub.publish(out);self.odom_pub.publish(out)
def main():
 rclpy.init();n=LaserOdomGuard()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.try_shutdown()
