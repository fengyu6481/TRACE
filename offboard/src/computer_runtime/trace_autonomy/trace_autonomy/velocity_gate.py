"""Only commanded input is /trace/cmd_requested. Starts disarmed."""
import pathlib
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

class VelocityGate(Node):
    def __init__(self):
        super().__init__('trace_velocity_gate')
        self.declare_parameter('region_file', '/home/ubuntu/ros2_ws/src/trace/autonomy_region.json')
        self.declare_parameter('allow_reverse', False)
        self.enabled = False
        self.command = Twist()
        self.command_at = 0.0
        self.scan_at = 0.0
        self.scan = None
        self.reason = 'disarmed'
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, '/trace/driver_cmd', 1)
        self.state = self.create_publisher(String, '/trace/gate_state', QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_report = None
        self.last_fault = None
        self.create_subscription(Twist, '/trace/cmd_requested', self.receive, 1)
        self.create_subscription(LaserScan, '/scan_raw', self.receive_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '/trace/arm', self.arm)
        self.create_service(Trigger, '/trace/stop', self.stop)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.report)

    def receive(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.command_at = 0.0
            return
        self.command = msg
        self.command_at = time.monotonic()

    def receive_scan(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(self.get_clock().now().nanoseconds * 1e-9 - stamp) < 0.5:
            self.scan, self.scan_at = msg, time.monotonic()

    def localization_check(self):
        fault=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/localization_fault.json')
        if fault.exists():raise ValueError('localization_fault_latched')
        try:state=json.loads((fault.parent/'odom_guard_state.json').read_text())
        except Exception:raise ValueError('odometry_not_ready')
        now=self.get_clock().now().nanoseconds*1e-9
        if not state.get('ready') or abs(now-state.get('last_good',0))>.5:raise ValueError('odometry_not_ready')

    def region(self):
        with open(self.get_parameter('region_file').value) as f:
            b = json.load(f)
        if not b.get('confirmed') or b.get('frame') != 'odom':
            raise ValueError('region_not_confirmed')
        if not (b['xmin'] < b['xmax'] and b['ymin'] < b['ymax']):
            raise ValueError('invalid_region')
        return b

    def arm(self, req, res):
        self.enabled = False
        self.command_at = 0.0
        if req.data:
            try:
                self.localization_check()
                self.region()
                if time.monotonic() - self.scan_at > 0.5:
                    raise ValueError('scan_stale')
                self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.05))
                self.enabled = True
            except Exception as e:
                res.success, res.message = False, str(e)
                self.pub.publish(Twist())
                return res
        self.get_logger().info('arm request: '+str(self.enabled))
        self.pub.publish(Twist())
        res.success, res.message = True, 'armed' if self.enabled else 'disarmed'
        return res

    def stop(self, req, res):
        self.enabled = False
        self.command_at = 0.0
        self.pub.publish(Twist())
        res.success, res.message = True, 'disarmed'
        return res

    def tick(self):
        out = Twist()
        self.reason = 'disarmed'
        if self.enabled:
            try:
                self.localization_check()
                now = time.monotonic()
                if now - self.command_at > 0.3:
                    raise ValueError('command_timeout')
                if now - self.scan_at > 0.5:
                    raise ValueError('scan_stale')
                b = self.region()
                t = self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                age = self.get_clock().now().nanoseconds * 1e-9 - (t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)
                # At 0.08 m/s, 0.5 s contributes 4 cm; the existing 12 cm stop reserve remains.
                if abs(age) > 0.5:
                    raise ValueError('pose_stale')
                q = t.transform.rotation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                reverse_limit = -0.03 if self.get_parameter('allow_reverse').value else 0.0
                v = min(0.08, max(reverse_limit, self.command.linear.x))
                w = min(0.18, max(-0.18, self.command.angular.z))
                radius = b.get('robot_radius', 0.32)
                # Check current footprint and next 0.5 seconds plus stopping margin.
                x, y = t.transform.translation.x, t.transform.translation.y
                for px,py in ((x,y),(x+math.cos(yaw)*v*0.5,y+math.sin(yaw)*v*0.5)):
                    if not (b['xmin']+radius <= px <= b['xmax']-radius and b['ymin']+radius <= py <= b['ymax']-radius):
                        raise ValueError('region_boundary')
                st = self.tf.lookup_transform('base_footprint', self.scan.header.frame_id, rclpy.time.Time())
                sq = st.transform.rotation
                syaw = math.atan2(2*(sq.w*sq.z+sq.x*sq.y),1-2*(sq.y*sq.y+sq.z*sq.z))
                valid = 0
                for i, r in enumerate(self.scan.ranges):
                    if math.isfinite(r) and self.scan.range_min <= r <= self.scan.range_max:
                        valid += 1
                        a = self.scan.angle_min + i*self.scan.angle_increment + syaw
                        sx = st.transform.translation.x + r*math.cos(a)
                        sy = st.transform.translation.y + r*math.sin(a)
                        # Keep a small clearance over the configured footprint.
                        stop_radius = max(.32, radius + 0.02)
                        distance = math.hypot(sx, sy)
                        if distance < stop_radius and (v != 0 or w != 0):
                            if abs(v) < 1e-6:
                                raise ValueError('obstacle_stop')
                            direction = 1 if v > 0 else -1
                            if sx * direction > 0 and abs(sy) <= stop_radius:
                                raise ValueError('obstacle_stop')
                if valid < 20:
                    raise ValueError('scan_invalid')
                out.linear.x, out.angular.z = v,w
                self.reason = 'armed'
            except Exception as e:
                self.reason = str(e)
                self.last_fault = dict(reason=self.reason,stamp=time.time())
                # Sensor or pose fault must be explicitly rearmed.
                if self.reason in ('scan_stale','pose_stale','scan_invalid','localization_fault_latched','odometry_not_ready'):
                    self.enabled = False
        self.pub.publish(out)

    def report(self):
        state = dict(last_fault=self.last_fault,armed=self.enabled, reason=self.reason, scan_age=round(time.monotonic()-self.scan_at,3), command_age=round(time.monotonic()-self.command_at,3))
        self.state.publish(String(data=json.dumps(state)))
        key = (self.enabled,self.reason)
        if key != self.last_report:
            self.get_logger().info(json.dumps(state))
            self.last_report = key

def main():
    rclpy.init()
    n = VelocityGate()
    try:
        rclpy.spin(n)
    finally:
        n.pub.publish(Twist())
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
