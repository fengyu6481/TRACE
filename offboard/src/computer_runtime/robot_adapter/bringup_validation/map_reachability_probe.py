#!/usr/bin/env python3
import rclpy,time,json,pathlib,numpy as np
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer,TransformListener
from trace_autonomy.planning import reachable,frontier_candidates,observation_candidates,yaw
rclpy.init();n=rclpy.create_node('trace_map_reachability_probe');tf=Buffer();listener=TransformListener(tf,n);maps=[]
s=n.create_subscription(OccupancyGrid,'/trace/bounded_map',maps.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));end=time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
t=tf.lookup_transform('map','base_footprint',rclpy.time.Time());p=(t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation));m=maps[-1]
g,free,dist=reachable(m,p);out=dict(pose=p,reachable_cells=int(np.isfinite(dist).sum()),frontiers=frontier_candidates(m,p,[]),observations=len(observation_candidates(m,p)),free_cells=int((g==0).sum()))
r=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/active_runtime.txt').read_text().strip();pathlib.Path(r,'map_reachability_live.json').write_text(json.dumps(out,indent=2));print(json.dumps(out),flush=True);n.destroy_node();rclpy.try_shutdown()
