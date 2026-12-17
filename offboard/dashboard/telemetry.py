"""Read-only ROS subscriptions and acquisition-time RGB-D sampling."""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def stamp(value):
    return value.sec + value.nanosec / 1e9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose(value):
    position = value.translation
    return (position.x, position.y, yaw(value.rotation))


def prepare_map(msg):
    info = msg.info
    origin = [info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation)]
    meta = dict(frame=msg.header.frame_id, width=info.width, height=info.height,
                resolution=info.resolution, origin=origin)
    cell_data = np.asarray(msg.data, dtype=np.int8)
    if not info.width or not info.height or not math.isfinite(info.resolution) or info.resolution <= 0:
        return None
    if not all(math.isfinite(x) for x in origin) or cell_data.size != info.width * info.height:
        return None
    key = hashlib.sha256(json.dumps(meta, sort_keys=True).encode() + cell_data.tobytes()).hexdigest()
    cells = cell_data.reshape(info.height, info.width)[::-1]
    image = np.full((*cells.shape, 3), (49, 43, 34), dtype=np.uint8)
    image[cells == 0] = (159, 145, 120)
    image[cells > 0] = (236, 229, 213)
    valid = ((cells >= 0) * 255).astype(np.uint8)
    # Frame the observed cells while keeping the original grid coordinate system.
    known = cv2.findNonZero(valid)
    bounds = list(cv2.boundingRect(known)) if known is not None else [0, 0, info.width, info.height]
    ok, encoded = cv2.imencode(".png", image)
    return (dict(meta, revision=key, known_bounds=bounds), encoded.tobytes()) if ok else None


@dataclass(frozen=True)
class RGBD:
    stamp: float
    age: float
    skew: float
    pose: tuple
    color: object
    depth: object
    info: object
    camera_tf: object


class Telemetry(Node):
    def __init__(self, fault_file, with_capture=False):
        super().__init__("trace_dashboard", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.fault_file = fault_file
        self.lock = threading.Lock()
        self.map_data = self.camera = self.robot_pose = self.last_clock = self.gate = None
        self.colors, self.depths, self.infos = (deque(maxlen=12) for _ in range(3))
        self.capture_enabled = with_capture
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.bridge = CvBridge()
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(CompressedImage, "/trace/capture/rgb/compressed",
                                 self.on_camera, qos_profile_sensor_data)
        self.create_subscription(String, "/trace/gate_state", self.on_gate, qos_profile_sensor_data)
        self.create_timer(0.12, self.on_pose)
        if with_capture:
            self.create_subscription(Image, "/trace/rgb/image_raw",
                                     lambda msg: self.queue(self.colors, msg), qos_profile_sensor_data)
            self.create_subscription(Image, "/trace/depth/image_raw",
                                     lambda msg: self.queue(self.depths, msg), QoSProfile(depth=6))
            self.create_subscription(CameraInfo, "/trace/rgb/camera_info",
                                     lambda msg: self.queue(self.infos, msg), qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def queue(self, collection, msg):
        with self.lock:
            collection.append(msg)

    def on_clock(self, msg):
        reading = stamp(msg.clock)
        with self.lock:
            if self.last_clock is None or reading != self.last_clock[0]:
                self.last_clock = (reading, time.monotonic())

    def on_gate(self, msg):
        try:
            state = json.loads(msg.data)
            if type(state["armed"]) is bool:
                with self.lock:
                    self.gate = (state, time.monotonic())
        except (KeyError, ValueError, TypeError):
            pass

    def on_map(self, msg):
        data = prepare_map(msg)
        if data:
            with self.lock:
                if self.map_data is None or data[0]["revision"] != self.map_data[0]["revision"]:
                    self.robot_pose = None
                self.map_data = data

    def on_camera(self, msg):
        if len(msg.data) > 4_000_000:
            return
        data = bytes(msg.data)
        if data.startswith(b"\xff\xd8"):
            with self.lock:
                if self.camera is None or self.camera[1] != stamp(msg.header.stamp):
                    self.camera = (data, stamp(msg.header.stamp), time.monotonic(), time.time_ns())

    def on_pose(self):
        try:
            transform = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except TransformException:
            return
        reading = stamp(transform.header.stamp)
        value = pose(transform.transform)
        if all(math.isfinite(number) for number in value):
            with self.lock:
                if self.robot_pose is None or self.robot_pose[1] != reading:
                    self.robot_pose = (value, reading, time.monotonic())

    def snapshot(self):
        now = self.now()
        received = time.monotonic()
        with self.lock:
            camera, grid, location, clock, gate = (
                self.camera, self.map_data, self.robot_pose, self.last_clock, self.gate
            )
        clock_live = bool(clock and received - clock[1] < 1.0)
        pose_live = bool(
            grid and grid[0]["frame"] == "map" and location and clock_live
            and received - location[2] < 1.0 and -0.15 <= now - location[1] < 0.6
            and not self.fault_file.exists()
        )
        camera_live = bool(camera and received - camera[2] < 2.5 and
                           (not clock_live or -0.5 <= now - camera[1] < 2.5))
        gate_live = bool(gate and clock_live and received - gate[1] < 2.5
                         and -0.25 <= now - gate[0].get("stamp", 0) < 2.5)
        return dict(
            camera=dict(live=camera_live, stamp=camera[1] if camera else None,
                        revision=str(camera[3]) if camera else None),
            map=grid[0] if grid else None,
            pose=dict(x=location[0][0], y=location[0][1], yaw=location[0][2],
                      stamp=location[1]) if pose_live else None,
            gate=gate[0] if gate_live else None,
        )

    def rgbd_since(self, last):
        with self.lock:
            colors, depths, infos = tuple(self.colors), tuple(self.depths), tuple(self.infos)
        if not colors or not depths or not infos:
            return
        for color in reversed(colors):
            reading = stamp(color.header.stamp)
            age = self.now() - reading
            if reading <= last or not 0 <= age <= 0.5:
                continue
            depth = min(depths, key=lambda msg: abs(stamp(msg.header.stamp) - reading))
            info = min(infos, key=lambda msg: abs(stamp(msg.header.stamp) - reading))
            skew = stamp(depth.header.stamp) - reading
            if abs(skew) > 0.05 or abs(stamp(info.header.stamp) - reading) > 0.05:
                continue
            if not (color.header.frame_id == depth.header.frame_id == info.header.frame_id
                    and color.width == depth.width == info.width
                    and color.height == depth.height == info.height
                    and depth.encoding in ("16UC1", "32FC1") and info.k[0] > 0 and info.k[4] > 0):
                continue
            acquisition = rclpy.time.Time.from_msg(color.header.stamp)
            try:
                base = self.buffer.lookup_transform("map", "base_footprint", acquisition)
                camera = self.buffer.lookup_transform("map", color.header.frame_id, acquisition)
            except TransformException:
                continue
            bgr = self.bridge.imgmsg_to_cv2(color, "bgr8")
            meters = self.bridge.imgmsg_to_cv2(depth, "passthrough").astype(np.float32)
            if depth.encoding == "16UC1":
                meters *= 0.001
            return RGBD(reading, age, skew, pose(base.transform), bgr, meters, info, camera)
