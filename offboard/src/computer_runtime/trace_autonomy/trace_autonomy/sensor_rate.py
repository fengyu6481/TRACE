"""Publish fresh, timestamp-matched serialized RGB/depth pairs at 5 Hz."""
import time,struct,json,pathlib,os
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from sensor_msgs.msg import Image,CameraInfo
class SensorRate(Node):
 def __init__(self):
  super().__init__('trace_sensor_rate')
  q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST)
  self.frames={k:deque(maxlen=6) for k in ('rgb/image_raw','depth/image_raw')}
  self.info=None;self.last=0.;self.pubs={};self.subs=[];self.stats={};self.n=0
  for suffix,typ in [('rgb/image_raw',Image),('depth/image_raw',Image),('rgb/camera_info',CameraInfo)]:
   self.pubs[suffix]=self.create_publisher(typ,'/trace/'+suffix,q)
   def receive(raw,key=suffix):
    if key=='rgb/camera_info':self.info=raw;return
    # Standard ROS 2 CDR encapsulation followed by Header.sec/nanosec.
    order='<' if raw[1]&1 else '>'
    sec,nsec=struct.unpack_from(order+'iI',raw,4);stamp=sec+nsec*1e-9
    self.frames[key].append((stamp,raw))
   self.subs.append(self.create_subscription(typ,'/depth_cam/'+suffix,receive,q,raw=True))
  self.create_timer(.2,self.tick)
 def tick(self):
  now=self.get_clock().now().nanoseconds*1e-9
  pairs=[(min(a[0],b[0]),a,b) for a in self.frames['rgb/image_raw'] for b in self.frames['depth/image_raw']
         if abs(a[0]-b[0])<=.04 and a[0]>self.last and 0<=now-min(a[0],b[0])<=.4]
  if pairs:
   _,a,b=max(pairs,key=lambda t:t[0])
   self.pubs['rgb/image_raw'].publish(a[1]);self.pubs['depth/image_raw'].publish(b[1]);self.last=a[0]
   if self.info:self.pubs['rgb/camera_info'].publish(self.info)
   self.n+=1;self.stats=dict(published=self.n,rgb_age=now-a[0],depth_age=now-b[0],skew=a[0]-b[0])
  self.stats.update(now=now,latest_input_age={k:(now-v[-1][0] if v else None) for k,v in self.frames.items()})
  (pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/home/ubuntu/ros2_ws/src/trace/data/autonomy_20261113'))/'relay_health.json').write_text(json.dumps(self.stats))
def main():
 rclpy.init();n=SensorRate()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.shutdown()
