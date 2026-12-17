"""Computer-only decode, RGBD synchronization, resize and camera intrinsics scaling."""
import copy,os,pathlib,json,time
from collections import deque
import numpy as np,cv2
cv2.setNumThreads(1)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import CompressedImage,Image,CameraInfo
from cv_bridge import CvBridge
class ImageProcessing(Node):
 def __init__(self):
  super().__init__('trace_image_processing');self.bridge=CvBridge();self.rgb=deque(maxlen=8);self.depth=deque(maxlen=8);self.info=None;self.last_stamp=0.;self.count=0;self.last_health=0.
  self.pr=self.create_publisher(Image,'/trace/rgb/image_raw',qos_profile_sensor_data);self.pd=self.create_publisher(Image,'/trace/depth/image_raw',qos_profile_sensor_data);self.pi=self.create_publisher(CameraInfo,'/trace/rgb/camera_info',qos_profile_sensor_data)
  self.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',self.on_rgb,qos_profile_sensor_data)
  self.create_subscription(Image,'/trace/capture/depth/image_raw',lambda m:self.depth.append(m),QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE))
  self.create_subscription(CameraInfo,'/trace/capture/rgb/camera_info',self.on_info,qos_profile_sensor_data)
  self.create_timer(.04,self.tick)
 def on_rgb(self,m):self.rgb.append(m)
 def on_info(self,m):self.info=m
 @staticmethod
 def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 def tick(self):
  now=self.get_clock().now().nanoseconds*1e-9
  if self.info is None:return
  pairs=[(min(self.stamp(a),self.stamp(b)),a,b) for a in self.rgb for b in self.depth if abs(self.stamp(a)-self.stamp(b))<=.04 and self.stamp(a)>self.last_stamp and 0<=now-min(self.stamp(a),self.stamp(b))<.5]
  if not pairs:return
  _,a,b=max(pairs,key=lambda p:p[0]);self.last_stamp=self.stamp(a)
  color=cv2.imdecode(np.frombuffer(a.data,np.uint8),cv2.IMREAD_COLOR)
  if color is None:return
  depth=self.bridge.imgmsg_to_cv2(b,'passthrough')
  if depth.shape[:2]!=color.shape[:2] or self.info.width!=color.shape[1] or self.info.height!=color.shape[0]:return
  h,w=color.shape[:2];color=cv2.resize(color,(w//2,h//2),interpolation=cv2.INTER_AREA);depth=depth[::2,::2].copy()
  rgb=self.bridge.cv2_to_imgmsg(color,'bgr8');dep=self.bridge.cv2_to_imgmsg(depth,b.encoding);rgb.header=a.header;dep.header=b.header
  info=copy.deepcopy(self.info);info.width=w//2;info.height=h//2;k=list(info.k);p=list(info.p)
  for i in (0,2,4,5):k[i]/=2
  for i in (0,2,3,5,6,7):p[i]/=2
  info.k=k;info.p=p;info.header=copy.deepcopy(a.header)
  self.pi.publish(info);self.pr.publish(rgb);self.pd.publish(dep);self.count+=1
  r=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/tmp'));r.mkdir(parents=True,exist_ok=True)
  if time.monotonic()-self.last_health>1:
   self.last_health=time.monotonic();(r/'image_processing_health.json').write_text(json.dumps(dict(host='computer',pairs=self.count,stamp=now,rgb_age=now-self.stamp(a),depth_age=now-self.stamp(b),skew=self.stamp(a)-self.stamp(b),size=[info.width,info.height],encoding=[rgb.encoding,dep.encoding])))
def main():
 rclpy.init();n=ImageProcessing()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.try_shutdown()
