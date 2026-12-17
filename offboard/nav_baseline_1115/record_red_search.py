"""Record a supervised TRACE search from startup through its terminal state."""
import argparse
import csv
import json
import math
import pathlib
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from tf2_ros import Buffer, TransformListener

import baseline as b

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--start-site', nargs=2, type=float, required=True)
args = parser.parse_args()
if not all(map(math.isfinite, args.start_site)):
    parser.error('--start-site requires finite coordinates')

session = b.session()
meta = json.loads((session / 'manifest.json').read_text())
output = session / 'search_recordings' / time.strftime('%Y%m%d_%H%M%S')
output.mkdir(parents=True)
print('RECORDING_DIR', output, flush=True)
rclpy.init()
node = rclpy.create_node('trace_search_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
latest = []
camera = node.create_subscription(CompressedImage, '/trace/capture/rgb/compressed',
                                  lambda msg: latest.__setitem__(slice(None), [msg]), qos_profile_sensor_data)
writer = None
process = None
points = []
clock_start = time.monotonic()
rate = 10
next_tick = clock_start
frame_index = 0
image = None
camera_stamp = None
camera_arrived = 0.
last_camera_msg = None
mission_path = None
try:
    with (output / 'trajectory.csv').open('w', newline='') as trajectory:
        table = csv.writer(trajectory)
        table.writerow(['video_frame', 'elapsed_s', 'robot_clock_s', 'camera_stamp_s',
                        'map_pose_stamp_s', 'x_m', 'y_m', 'yaw_rad', 'camera_fresh'])
        while True:
            rclpy.spin_once(node, timeout_sec=.012)
            now = time.monotonic()
            if latest and latest[0] is not last_camera_msg:
                last_camera_msg = latest[0]
                decoded = cv2.imdecode(np.frombuffer(last_camera_msg.data, np.uint8), cv2.IMREAD_COLOR)
                if decoded is not None:
                    image = decoded
                    t = last_camera_msg.header.stamp
                    camera_stamp = t.sec + t.nanosec * 1e-9
                    camera_arrived = now
            if writer is None and image is not None:
                height, width = image.shape[:2]
                writer = cv2.VideoWriter(str(output / 'camera.mp4'),
                                         cv2.VideoWriter_fourcc(*'mp4v'), rate, (width, height))
                if not writer.isOpened():
                    raise RuntimeError('MP4 writer could not open')
                next_tick = now
            if writer is None:
                if now - clock_start > 15:
                    raise RuntimeError('No camera frame within 15 seconds')
                continue
            if now < next_tick:
                continue
            next_tick += 1 / rate
            robot_now = node.get_clock().now().nanoseconds * 1e-9
            fresh = now - camera_arrived < .6
            frame = cv2.resize(image, (width, height)) if image.shape[:2] != (height,width) else image.copy()
            if not fresh:
                cv2.putText(frame, 'CAMERA STREAM GAP', (12, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            .65, (0, 0, 255), 2)
            writer.write(frame)
            pose = None
            try:
                tf = buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                t = tf.header.stamp
                stamp = t.sec + t.nanosec * 1e-9
                q = tf.transform.rotation
                p = tf.transform.translation
                if 0 <= robot_now - stamp < .5:
                    pose = [stamp, p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
            except Exception:
                pass
            points.append(pose)
            table.writerow([frame_index, round(now-clock_start, 3), robot_now, camera_stamp,
                            *(pose or ['', '', '', '']), int(fresh)])
            trajectory.flush()
            frame_index += 1
            if process is None and frame_index >= rate and fresh:
                print('RECORDING_ACTIVE', frame_index, flush=True)
                process = subprocess.Popen([sys.executable, '-u', str(b.TOOLS/'search_red.py'),
                                            '--supervised', '--start-site', *map(str, args.start_site)])
            if process is not None and process.poll() is not None:
                break
finally:
    if process is not None and process.poll() is None:
        process.terminate()
        process.wait()
    if writer is not None:
        writer.release()
    node.destroy_node()
    rclpy.try_shutdown()

ref = pathlib.Path(meta['reference_manifest']).parent
candidates = sorted(ref.glob('*.yaml'))
for candidate in candidates:
    config = yaml.safe_load(candidate.read_text())
    if isinstance(config,dict) and {'image','resolution','origin'} <= config.keys():
        break
else:
    raise RuntimeError('Saved occupancy map YAML unavailable')
canvas = cv2.imread(str(candidate.parent / config['image']))
if canvas is None:
    raise RuntimeError('Saved occupancy map image unavailable')
scale = 4
canvas = cv2.resize(canvas, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
origin_x, origin_y, yaw = config['origin']
c,s = math.cos(yaw),math.sin(yaw)
def pixel(x, y):
    dx,dy = x-origin_x,y-origin_y
    return (round((c*dx+s*dy)/config['resolution']*scale),
            canvas.shape[0]-1-round((-s*dx+c*dy)/config['resolution']*scale))
previous = None
valid = [p for p in points if p is not None]
for pose in points:
    if pose is not None and previous is not None:
        if 0 <= pose[0]-previous[0] < .6 and math.dist(previous[1:3], pose[1:3]) < .2:
            cv2.line(canvas, pixel(*previous[1:3]), pixel(*pose[1:3]), (210, 80, 20), 2)
    previous = pose
if valid:
    for label, p, color in [('START',valid[0],(20,140,20)), ('END',valid[-1],(20,20,200))]:
        pt = pixel(*p[1:3])
        cv2.circle(canvas,pt,4,color,-1)
        cv2.putText(canvas,label,(pt[0]+5,pt[1]-4),cv2.FONT_HERSHEY_SIMPLEX,.35,color,1)
if not cv2.imwrite(str(output/'trajectory.png'),canvas):
    raise RuntimeError('Trajectory image could not be saved')
capture = cv2.VideoCapture(str(output/'camera.mp4'))
decoded, _ = capture.read()
capture.release()
if not decoded:
    raise RuntimeError('Recorded MP4 could not be decoded')
print('RECORDING_VERIFIED', frame_index, 'frames;', len(valid), 'map poses', flush=True)
raise SystemExit(process.returncode)

