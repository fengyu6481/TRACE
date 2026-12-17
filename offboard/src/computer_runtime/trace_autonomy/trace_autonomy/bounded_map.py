import json, math, copy
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener

class BoundedMap(Node):
    def __init__(self):
        super().__init__('trace_bounded_map')
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(OccupancyGrid,'/trace/bounded_map',qos)
        self.latest=None
        self.create_subscription(OccupancyGrid,'/map',self.receive,qos)
        self.create_timer(1.0,self.publish_map)

    def receive(self,m):
        self.latest=m
        self.publish_map()

    def publish_map(self):
        if self.latest is None:return
        try:
            with open('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json') as f:b=json.load(f)
            if not b['confirmed']:return
            t=self.tf.lookup_transform('odom',self.latest.header.frame_id,rclpy.time.Time())
            q=t.transform.rotation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            m=copy.deepcopy(self.latest);h,w=m.info.height,m.info.width
            yy,xx=np.indices((h,w),dtype=np.float64)
            origin=m.info.origin
            oq=origin.orientation
            oyaw=math.atan2(2*(oq.w*oq.z+oq.x*oq.y),1-2*(oq.y*oq.y+oq.z*oq.z))
            cx=(xx+.5)*m.info.resolution;cy=(yy+.5)*m.info.resolution
            mx=origin.position.x+np.cos(oyaw)*cx-np.sin(oyaw)*cy
            my=origin.position.y+np.sin(oyaw)*cx+np.cos(oyaw)*cy
            x=t.transform.translation.x+np.cos(yaw)*mx-np.sin(yaw)*my
            y=t.transform.translation.y+np.sin(yaw)*mx+np.cos(yaw)*my
            outside=(x<b['xmin'])|(x>b['xmax'])|(y<b['ymin'])|(y>b['ymax'])
            arr=np.asarray(m.data,dtype=np.int8).reshape(h,w).copy();arr[outside]=100
            # The robot physically occupies its own footprint: clear only unknown self cells.
            try:
                robot=self.tf.lookup_transform('odom','base_footprint',rclpy.time.Time()).transform.translation
                # Rasterize cells touched by the known self footprint; include half cell diagonal.
                selfradius=b.get('robot_radius',.30)+m.info.resolution/math.sqrt(2)
                selfmask=((x-robot.x)**2+(y-robot.y)**2<selfradius**2)&~outside
                arr[selfmask & (arr<0)]=0
            except Exception:pass
            m.data=arr.ravel().tolist()
            self.pub.publish(m)
        except Exception as e:
            self.get_logger().warn('map boundary unavailable: '+str(e),throttle_duration_sec=5)

def main():
    rclpy.init();n=BoundedMap()
    try:rclpy.spin(n)
    finally:n.destroy_node();rclpy.shutdown()
