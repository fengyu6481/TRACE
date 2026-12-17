"""Bind this stationary odometry epoch to a user-measured rectangular site."""
import argparse
import hashlib
import json
import math
import pathlib
import time
import uuid

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener

import baseline as b


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, c):
    co, si = math.cos(a[2]), math.sin(a[2])
    return [a[0] + co*c[0] - si*c[1], a[1] + si*c[0] + co*c[1], wrap(a[2]+c[2])]


def inverse(a):
    co, si = math.cos(a[2]), math.sin(a[2])
    return [-co*a[0]-si*a[1], si*a[0]-co*a[1], wrap(-a[2])]


parser = argparse.ArgumentParser(description=__doc__)
for field in ('x', 'y', 'yaw-deg', 'width', 'height'):
    parser.add_argument('--'+field, type=float, required=True)
args = parser.parse_args()
if not all(math.isfinite(v) for v in vars(args).values()) or not (0 < args.x < args.width and 0 < args.y < args.height):
    raise RuntimeError('invalid user-measured site coordinates')
r = b.session()
meta = json.loads((r/'manifest.json').read_text())
rr = meta['robot_runtime']
code = """import json,pathlib,time
r=pathlib.Path(RUNTIME)
process=json.loads((r/'hardware.process.json').read_text())
pid=process['pid']
print(json.dumps(dict(now=time.time(),health=json.loads((r/'robot_health.json').read_text()),
 robot_boot_id=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
 hardware_pid=pid,hardware_start_ticks=pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[21])))
""".replace('RUNTIME', repr(rr))
state = json.loads(b.remote_python(code))
h = state['health'];last=h['last']
gate=last['/trace/gate_state'];motor=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
if not 0<=state['now']-h['stamp']<3 or any(not 0<=state['now']-v['time']<3 for v in (gate,motor,cmd)) or gate['armed'] or len(motor['motor_rps'])!=4 or any(v!=0 for _,v in motor['motor_rps']) or any(cmd[k]!=0 for k in ('linear_x','linear_y','angular_z')):
    raise RuntimeError('fresh disarmed stationary hardware evidence required')
rclpy.init()
node=rclpy.create_node('register_measured_site_start',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,node);poses=[];stamps=set()
try:
    end=time.monotonic()+6
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.02)
        try:
            t=tf.lookup_transform('odom','base_footprint',rclpy.time.Time())
            stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
            age=node.get_clock().now().nanoseconds*1e-9-stamp
            if stamp in stamps or not 0<=age<.3:
                continue
            v=t.transform.translation;q=t.transform.rotation
            poses.append([v.x,v.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]);stamps.add(stamp)
        except Exception:
            continue
finally:
    node.destroy_node();rclpy.try_shutdown()
if len(poses)<20:
    raise RuntimeError('fresh odom missing')
values=np.array(poses);values[:,2]=np.unwrap(values[:,2]);span=np.ptp(values,axis=0)
if max(span[:2])>.02 or span[2]>math.radians(2):
    raise RuntimeError('stationary odometry unstable')
odom=np.median(values,axis=0).tolist();site=[args.x,args.y,math.radians(args.yaw_deg)]
anchor=compose(site,inverse(odom))
process=json.loads((r/'line_odometry.process.json').read_text())
pid=process['pid']
identity=dict(pid=pid,start_ticks=pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[21],cmdline=pathlib.Path('/proc/'+str(pid)+'/cmdline').read_bytes().replace(b'\0',b' ').decode())
version='laboratory_upright_'+uuid.uuid4().hex[:12]
record=dict(version=version,registered_at=time.time(),site_frame=version,session_id=meta['session_id'],
 width_m=args.width,height_m=args.height,axes=dict(origin='physical rectangle lower-left corner',x='diagram right',y='diagram up',yaw_zero='diagram right',yaw_positive='counterclockwise'),
 user_reported_pose=site,heading='diagram up',site_from_odom=anchor,odom_at_registration=odom,
 stationary_samples=len(poses),stationary_pose_peak_to_peak=span.tolist(),robot_boot_id=state['robot_boot_id'],hardware_pid=state['hardware_pid'],hardware_start_ticks=state['hardware_start_ticks'],
 odometry_process_identity=identity,physical_basis='user reports chassis center (0.40,0.40)m and nose up; dimensions 3m right-left by 4m up-down from prior confirmed site',
 motion_permitted=False,navigation_verified=False,global_localization_verified=False,
 validity='this physical placement and current odometry epoch only; re-anchor after manual movement, restart or odometry reset',
 old_map_id=meta['map_id'],old_map_transform_validated=False)
visual=r/'visual_pose_diagnostic.json'
if visual.exists():
    v=json.loads(visual.read_text())
    if v.get('visual_estimate_available') and time.time()-v['at']<600 and v['map_id']==meta['map_id']:
        tentative=compose(site,inverse(v['pose']))
        record['old_map_alignment_diagnostic']=dict(site_from_old_map=tentative,source=str(visual),validated=False,basis='overlapping P1A RGBD keyframe estimate; LiDAR-map gate failed')
        p1=json.loads((r/'observation_points/P1.json').read_text())
        record['P1A_site_diagnostic_only']=compose(tentative,p1['pose'])
out=r/'site_anchors';out.mkdir(exist_ok=True)
path=out/(version+'.json');b.save(path,record)
b.save(r/'site_anchor_current.json',record);b.save(b.BASE.parent/'site_anchor_current.json',dict(record_path=str(path),version=version,session_id=meta['session_id'],motion_permitted=False))
meta.update(site_anchor=str(path),site_frame=version,site_start_pose=site,site_anchor_mode='user_measured_current_placement',old_map_localization_qualified=False,
 navigation_relocalization_validated=False,static_check_passed=False,project_start_pose_binding_valid=False,motion_permitted=False,
 initialization_basis='current physical site pose explicitly reported by user; previous parking pose is not an automatic restart prior',
 calibration_next_stage='verify upright site geometry and repair/rebuild map correspondence before navigation')
b.save(r/'manifest.json',meta)
print(json.dumps(record))
