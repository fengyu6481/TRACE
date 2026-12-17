"""Cross-check current pose against persisted P1 RGB-D keyframes. No TF or control output."""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener

import baseline as b

r = b.session()
meta = json.loads((r / 'manifest.json').read_text())
proof = json.loads((r / 'scan_map_localization.json').read_text())
if proof.get('session_id') != meta['session_id'] or time.time() - proof['at'] > 180:
    raise RuntimeError('fresh same-session diagnostic capture required')
def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def parked():
    query = ("import json,pathlib,time; print(json.dumps([time.time(),json.loads(pathlib.Path("
             + repr(meta['robot_runtime'] + '/robot_health.json') + ").read_text())]))")
    now, health = json.loads(b.remote_python(query))
    last = health['last']
    gate = last['/trace/gate_state']
    motors = last['/ros_robot_controller/set_motor']
    command = last['/trace/driver_cmd']
    if (not 0 <= now - health['stamp'] < 3
        or any(not 0 <= now - row['time'] < 3 for row in (gate, motors, command))
        or gate['armed'] or len(motors['motor_rps']) != 4 or any(v != 0 for _, v in motors['motor_rps'])
        or any(command[k] != 0 for k in ('linear_x', 'linear_y', 'angular_z'))):
        raise RuntimeError('fresh parked hardware evidence required')
    return health['stamp']


parked()
rclpy.init()
node = rclpy.create_node('trace_visual_pose_diagnostic', parameter_overrides=[Parameter('use_sim_time', value=True)])
tf = Buffer()
listener = TransformListener(tf, node)
images = []
infos = []
image_sub = node.create_subscription(CompressedImage, '/trace/capture/rgb/compressed', images.append, qos_profile_sensor_data)
info_sub = node.create_subscription(CameraInfo, '/trace/capture/rgb/camera_info', infos.append, qos_profile_sensor_data)
captures = {}
try:
    end = time.monotonic() + 10
    while time.monotonic() < end and len(captures) < 5:
        rclpy.spin_once(node, timeout_sec=.05)
        if not images or not infos:
            continue
        image, info = images[-1], infos[-1]
        acquired = stamp(image)
        age = node.get_clock().now().nanoseconds * 1e-9 - acquired
        if acquired in captures or not 0 <= age < .5 or image.header.frame_id != info.header.frame_id:
            continue
        try:
            camera = tf.lookup_transform('base_footprint', image.header.frame_id, rclpy.time.Time()).transform
        except Exception:
            continue
        current = cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_COLOR)
        if current is None or current.shape[:2] != (info.height, info.width):
            continue
        captures[acquired] = (current, info, camera)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
if len(captures) < 3:
    raise RuntimeError('too few fresh camera frames with intrinsics and camera transform')

sift = cv2.SIFT_create(nfeatures=1200, contrastThreshold=.02)
matcher = cv2.BFMatcher()
folder = r / 'observation_points/P1/clear_validation'
keyframes = sorted(folder.glob('frame_[0-9][0-9][0-9].json'))[::2]


def compare(path, current_features, info, camera):
    height, width = info.height, info.width
    live_kp, live_desc = current_features
    row = json.loads(path.read_text())
    ref = np.load(path.with_name(path.stem + '_bgr.npy'))
    depth = np.load(row['depth']).astype(float) * .001
    h, w = depth.shape
    ref = cv2.resize(ref, (width, height), interpolation=cv2.INTER_CUBIC)
    kp, desc = sift.detectAndCompute(ref, None)
    if desc is None or live_desc is None:
        return None
    reverse = {m.queryIdx: m.trainIdx for m in matcher.match(live_desc, desc)}
    pairs = [p[0] for p in matcher.knnMatch(desc, live_desc, k=2)
             if len(p) == 2 and p[0].distance < .75 * p[1].distance
             and reverse.get(p[0].trainIdx) == p[0].queryIdx]
    pixels = []
    live = []
    zs = []
    for match in pairs:
        u, v = kp[match.queryIdx].pt
        u, v = u * w / width, v * h / height
        x, y = round(u), round(v)
        if x < 2 or y < 2 or x >= w - 2 or y >= min(h - 2, 145):
            continue
        patch = depth[y-2:y+3, x-2:x+3].ravel()
        patch = patch[(patch > 1.5) & (patch < 7.)]
        if len(patch) < 18 or np.ptp(patch) > .25:
            continue
        pixels.append([u, v])
        live.append(live_kp[match.trainIdx].pt)
        zs.append(np.median(patch))
    if len(zs) < 12:
        return None
    k = np.asarray(row['intrinsics']).reshape(3, 3)
    distortion = np.asarray(row['distortion'])
    rays = cv2.undistortPoints(np.asarray(pixels).reshape(-1, 1, 2), k, distortion).reshape(-1, 2)
    reference_points = np.column_stack((rays, np.ones(len(rays)))) * np.asarray(zs)[:, None]
    k_live = np.asarray(info.k).reshape(3, 3)
    live_distortion = np.asarray(info.d)
    screen = np.asarray(live)
    ok, rv, tv, inliers = cv2.solvePnPRansac(reference_points, screen, k_live, live_distortion,
        iterationsCount=500, reprojectionError=2.5, confidence=.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inliers is None or len(inliers) < 12:
        return None
    ii = inliers.ravel()
    rv, tv = cv2.solvePnPRefineLM(reference_points[ii], screen[ii], k_live, live_distortion, rv, tv)
    rotation = cv2.Rodrigues(rv)[0].T
    translation = -(rotation @ tv).ravel()
    proj = cv2.projectPoints(reference_points[ii], rv, tv, k_live, live_distortion)[0].reshape(-1, 2)
    error = np.linalg.norm(proj - screen[ii], axis=1)
    ref_camera = row['camera_transform_map']
    map_from_ref = Rotation.from_quat(ref_camera['rotation_xyzw']).as_matrix()
    map_from_live = map_from_ref @ rotation
    q, t = camera.rotation, camera.translation
    base_from_camera = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    base_camera_offset = np.array([t.x, t.y, t.z])
    map_from_base = map_from_live @ base_from_camera.T
    base_xyz = map_from_ref @ translation + ref_camera['translation'] - map_from_base @ base_camera_offset
    yaw = math.atan2(map_from_base[1, 0], map_from_base[0, 0])
    return dict(keyframe=str(path), pose=[*base_xyz[:2].tolist(), yaw],
        z=float(base_xyz[2]), tilt_deg=float(np.degrees(np.arccos(np.clip(map_from_base[2, 2], -1, 1)))),
        correspondences=len(zs), inliers=len(ii), p95_px=float(np.percentile(error, 95)),
        span_px=np.ptp(screen[ii], axis=0).tolist(), depth_span_m=float(np.ptp(np.asarray(zs)[ii])))


results = []
poses = []
for acquired, (image, info, camera) in captures.items():
    current_features = sift.detectAndCompute(image, None)
    fits = [fit for path in keyframes if (fit := compare(path, current_features, info, camera))]
    accepted = [fit['pose'] for fit in fits if fit['inliers'] >= 25 and fit['p95_px'] <= 2.5
                and fit['span_px'][0] >= .4 * info.width and fit['span_px'][1] >= .15 * info.height
                and fit['depth_span_m'] >= 1. and abs(fit['z']) < .10 and fit['tilt_deg'] < 4.]
    if len(accepted) >= 3:
        values = np.array(accepted)
        values[:, 2] = np.unwrap(values[:, 2])
        if np.ptp(values, axis=0).max() <= .10:
            poses.append(np.median(values, axis=0))
    results.append(dict(acquired=acquired, fits=fits, qualified_keyframes=len(accepted)))
qualified = len(poses) >= 3
estimate = None
span = None
if qualified:
    values = np.array(poses)
    values[:, 2] = np.unwrap(values[:, 2])
    span = np.ptp(values, axis=0).tolist()
    qualified = max(span[:2]) <= .06 and span[2] <= .05
    if qualified:
        estimate = np.median(values, axis=0).tolist()
report = dict(at=time.time(), map_id=meta['map_id'], session_id=meta['session_id'],
              source_scan_stamp=proof['scan_stamp'], parked_health_stamp=parked(),
              pose=estimate, pose_peak_to_peak=span, fresh_frames=len(captures),
              repeatable_frames=len(poses), visual_estimate_available=qualified,
              results=results, navigation_verified=False, diagnostic_only=True,
              reference_scope='P1A keyframes with overlapping field of view')
b.save(r / 'visual_pose_diagnostic.json', report)
print(json.dumps({k: v for k, v in report.items() if k != 'results'}))
