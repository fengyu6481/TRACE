"""Convert current LaserScan endpoints into base-frame XYZ without changing time."""
import math,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import LaserScan,PointCloud2,PointField
from tf2_ros import Buffer,TransformListener
class ScanPoints(Node):
 def __init__(self):
  super().__init__('trace_scan_points');self.last=0.;self.tf=Buffer();self.listener=TransformListener(self.tf,self)
  q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
  self.pub=self.create_publisher(PointCloud2,'/trace/laser/points',q)
  self.create_subscription(LaserScan,'/scan_raw',self.receive,q)
 def receive(self,m):
  if time.monotonic()-self.last<.08:return
  self.last=time.monotonic()
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if abs(self.get_clock().now().nanoseconds*1e-9-stamp)>.4:return
  try:t=self.tf.lookup_transform('base_footprint',m.header.frame_id,rclpy.time.Time.from_msg(m.header.stamp)).transform
  except Exception:return
  q=t.rotation;x,y,z,w=q.x,q.y,q.z,q.w
  rot=np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
  rr=np.asarray(m.ranges,dtype=np.float32);angle=m.angle_min+np.arange(len(rr))*m.angle_increment
  good=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(8.,m.range_max))
  if good.sum()<80:return
  pts=np.column_stack((rr[good]*np.cos(angle[good]),rr[good]*np.sin(angle[good]),np.zeros(good.sum())))
  pts=(pts@rot.T+np.array([t.translation.x,t.translation.y,t.translation.z])).astype('<f4')
  out=PointCloud2();out.header=m.header;out.header.frame_id='base_footprint';out.height=1;out.width=len(pts)
  out.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
  out.point_step=12;out.row_step=12*len(pts);out.is_dense=True;out.data=pts.tobytes();self.pub.publish(out)
def main():
 rclpy.init();n=ScanPoints()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.try_shutdown()
