"""Low-rate registered depth cloud. Preserves original acquisition stamp."""
import time
import numpy as np
import cv2
cv2.setNumThreads(1)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2,PointField
from cv_bridge import CvBridge
class DepthObstacles(Node):
 def __init__(self):
  super().__init__('trace_depth_obstacles')
  self.info=None;self.last=0.;self.bridge=CvBridge()
  self.pub=self.create_publisher(PointCloud2,'/trace/depth/points',qos_profile_sensor_data)
  self.create_subscription(CameraInfo,'/trace/rgb/camera_info',self.on_info,qos_profile_sensor_data)
  self.create_subscription(Image,'/trace/depth/image_raw',self.on_depth,qos_profile_sensor_data)
 def on_info(self,m):self.info=m
 def on_depth(self,m):
  if self.info is None or time.monotonic()-self.last<.2:return
  self.last=time.monotonic()
  if m.header.frame_id!=self.info.header.frame_id:return
  if m.width!=self.info.width or m.height!=self.info.height:return
  raw=self.bridge.imgmsg_to_cv2(m,'passthrough')
  if m.encoding=='16UC1':z=raw[::6,::6].astype(np.float32)*.001
  elif m.encoding=='32FC1':z=raw[::6,::6].astype(np.float32)
  else:return
  vv,uu=np.mgrid[0:m.height:6,0:m.width:6]
  pixels=np.stack((uu,vv),axis=-1).astype(np.float32).reshape(-1,1,2)
  k=np.array(self.info.k).reshape(3,3)
  xy=cv2.undistortPoints(pixels,k,np.array(self.info.d)).reshape(-1,2)
  zz=z.reshape(-1)
  valid=np.isfinite(zz)&(zz>.25)&(zz<3.)
  pts=np.column_stack((xy[:,0]*zz,xy[:,1]*zz,zz))[valid].astype('<f4')
  cloud=PointCloud2();cloud.header=m.header;cloud.height=1;cloud.width=len(pts)
  cloud.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
  cloud.is_bigendian=False;cloud.point_step=12;cloud.row_step=len(pts)*12
  cloud.is_dense=True;cloud.data=pts.tobytes();self.pub.publish(cloud)
def main():
 rclpy.init();n=DepthObstacles()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.shutdown()
