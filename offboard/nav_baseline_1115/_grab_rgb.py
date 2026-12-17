"""Grab one live RGB frame from the bridged camera topic. Read-only, no motion."""
import pathlib
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

OUT = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/grab.jpg')

rclpy.init()
node = Node('grab_one_rgb', parameter_overrides=[Parameter('use_sim_time', value=True)])
frames = []
node.create_subscription(CompressedImage, '/trace/capture/rgb/compressed', frames.append,
                         qos_profile_sensor_data)
import time
start = time.monotonic()
while time.monotonic() - start < 15 and not frames:
    rclpy.spin_once(node, timeout_sec=0.1)
if not frames:
    print('NO_FRAME')
    raise SystemExit(1)
OUT.write_bytes(bytes(frames[-1].data))
print('SAVED', OUT, len(frames[-1].data), 'bytes, stamp', frames[-1].header.stamp.sec)
