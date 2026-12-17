"""Computer-only user-anchored site pose display. No control, map or TF publishers."""
import json
import math
import pathlib
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener

import baseline as b


def compose(a, c):
    co, si = math.cos(a[2]), math.sin(a[2])
    return [a[0]+co*c[0]-si*c[1], a[1]+si*c[0]+co*c[1],
            math.atan2(math.sin(a[2]+c[2]), math.cos(a[2]+c[2]))]


def identity_matches(identity):
    pid = identity['pid']
    try:
        return (pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[21] == identity['start_ticks']
                and pathlib.Path('/proc/'+str(pid)+'/cmdline').read_bytes().replace(b'\0', b' ').decode() == identity['cmdline'])
    except FileNotFoundError:
        return False


def main():
    r = b.session()
    anchor = json.loads((r/'site_anchor_current.json').read_text())
    rclpy.init()
    node = rclpy.create_node('trace_measured_site_pose', parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf = Buffer();listener = TransformListener(tf, node)
    pub = node.create_publisher(PoseStamped, '/trace/site_pose', 5)
    last = 0.;stamp_seen = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic()-last < .2:
                continue
            last = time.monotonic()
            status = dict(at=time.time(), site_frame=anchor['site_frame'], session_id=anchor['session_id'],
                ready=False, pose=None, motion_permitted=False, navigation_verified=False,
                basis='user-measured physical placement plus current-epoch checked odometry',
                old_map_localization_qualified=False)
            try:
                current = json.loads((r/'site_anchor_current.json').read_text())
                if current['version'] != anchor['version']:
                    raise ValueError('anchor_changed_restart_site_pose')
                if not identity_matches(anchor['odometry_process_identity']):
                    raise ValueError('odometry_epoch_changed')
                if (b.ROOT/'data/localization_fault.json').exists():
                    raise ValueError('localization_fault_latched')
                t = tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                acquired = t.header.stamp.sec + t.header.stamp.nanosec*1e-9
                age = node.get_clock().now().nanoseconds*1e-9 - acquired
                if not 0<=age<.3:
                    raise ValueError('checked_odometry_stale')
                q=t.transform.rotation;v=t.transform.translation
                p=compose(anchor['site_from_odom'], [v.x,v.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
                status.update(ready=True,pose=p,yaw_degrees=math.degrees(p[2]),odom_stamp=acquired,odom_age=age,
                    origin='physical rectangle lower-left',x_direction='right',y_direction='up')
                if acquired != stamp_seen:
                    message=PoseStamped();message.header=t.header;message.header.frame_id=anchor['site_frame']
                    message.pose.position.x=p[0];message.pose.position.y=p[1]
                    message.pose.orientation.z=math.sin(p[2]/2);message.pose.orientation.w=math.cos(p[2]/2)
                    pub.publish(message);stamp_seen=acquired
            except Exception as error:
                status['reason']=str(error)
            path=r/'site_pose_health.tmp';b.save(path,status);path.replace(r/'site_pose_health.json')
    finally:
        node.destroy_node();rclpy.try_shutdown()


if __name__ == '__main__':
    main()
