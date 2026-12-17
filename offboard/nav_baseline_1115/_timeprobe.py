import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock

rclpy.init()
n = Node('time_probe')
hits = {'scan': 0, 'scan_rel': 0, 'clock': 0}
last = {}


def mk(tag):
    def cb(m):
        hits[tag] += 1
        last[tag] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if tag != 'clock' else m.clock.sec + m.clock.nanosec * 1e-9
    return cb


n.create_subscription(Clock, '/clock', mk('clock'), 10)
n.create_subscription(LaserScan, '/scan_raw', mk('scan'), qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan_raw', mk('scan_rel'),
                      QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
t0 = time.monotonic()
while time.monotonic() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.05)
    if hits['scan'] and time.monotonic() - t0 > 3:
        break

wall = time.time()
print('elapsed      %.1f s' % (time.monotonic() - t0))
print('counts       %s' % hits)
print('local_wall   %.3f' % wall)
for k in ('clock', 'scan', 'scan_rel'):
    if k in last:
        print('%-12s %.3f  offset %+.3f s' % (k, last[k], last[k] - wall))
n.destroy_node()
rclpy.try_shutdown()
