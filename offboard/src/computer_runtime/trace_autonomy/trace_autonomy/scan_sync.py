"""Release original laser scans only after matching checked acquisition-time odometry."""
import json,os,pathlib,time
from collections import OrderedDict
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
class ScanSync(Node):
 def __init__(self):
  super().__init__('trace_scan_sync');self.scans=OrderedDict();self.accepted=0;self.missing=0;self.delays=[]
  self.pub=self.create_publisher(LaserScan,'/trace/scan',qos_profile_sensor_data)
  self.create_subscription(LaserScan,'/scan_raw',self.scan,qos_profile_sensor_data)
  self.create_subscription(Odometry,'/trace/odom_checked',self.odom,qos_profile_sensor_data)
  self.create_timer(2.,self.health)
 @staticmethod
 def key(m):return m.header.stamp.sec*1000000000+m.header.stamp.nanosec
 def scan(self,m):
  self.scans[self.key(m)]=m
  while len(self.scans)>30:self.scans.popitem(last=False)
 def odom(self,m):
  k=self.key(m);scan=self.scans.pop(k,None)
  if scan is None:self.missing+=1;return
  age=(self.get_clock().now().nanoseconds-k)*1e-9
  if not 0<=age<=.5:return
  self.pub.publish(scan);self.accepted+=1;self.delays.append(age);self.delays=self.delays[-200:]
  for old in list(self.scans):
   if old<k:self.scans.pop(old,None)
 def health(self):
  d=sorted(self.delays)
  path=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/home/ubuntu/ros2_ws/src/trace/data'))/'scan_sync_health.json'
  path.write_text(json.dumps(dict(stamp=time.time(),accepted=self.accepted,missing=self.missing,delay_p95=d[int(.95*(len(d)-1))] if d else None)))
def main():
 rclpy.init();n=ScanSync()
 try:rclpy.spin(n)
 finally:n.destroy_node();rclpy.try_shutdown()
