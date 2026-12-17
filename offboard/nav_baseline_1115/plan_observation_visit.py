"""Request an actual Nav2 path while parked; do not arm or move."""
import argparse,json,math,time
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from nav2_msgs.action import ComputePathToPose
import baseline as b
parser=argparse.ArgumentParser();parser.add_argument('--point',choices=['P1A','P1B'],required=True);a=parser.parse_args()
r=b.session();m=json.loads((r/'manifest.json').read_text());point=json.loads((r/'observation_points'/(a.point+'.json')).read_text())
if point['map_id']!=m['map_id'] or point['session_id']!=m['session_id']:raise RuntimeError('point/map epoch mismatch')
anchor=json.loads((r/'site_anchor_current.json').read_text())
identity_query="import json,pathlib; pid="+str(anchor['hardware_pid'])+"; print(json.dumps({'boot':pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip(),'ticks':pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[21]}))"
identity=json.loads(b.remote_python(identity_query))
if identity!={'boot':anchor['robot_boot_id'],'ticks':anchor['hardware_start_ticks']}:raise RuntimeError('hardware epoch changed')
rclpy.init();n=rclpy.create_node('plan_observation_visit',parameter_overrides=[Parameter('use_sim_time',value=True)]);client=ActionClient(n,ComputePathToPose,'/compute_path_to_pose')
def finish(f,timeout):
 end=time.monotonic()+timeout
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 if not f.done():raise RuntimeError('planner timeout')
 return f.result()
try:
 if not client.wait_for_server(timeout_sec=5):raise RuntimeError('planner unavailable')
 g=ComputePathToPose.Goal();g.goal.header.frame_id='map';g.goal.header.stamp=n.get_clock().now().to_msg();x,y,yaw=point['pose'];g.goal.pose.position.x=x;g.goal.pose.position.y=y;g.goal.pose.orientation.z=math.sin(yaw/2);g.goal.pose.orientation.w=math.cos(yaw/2);g.planner_id='GridBased';g.use_start=False
 handle=finish(client.send_goal_async(g),8)
 if not handle.accepted:raise RuntimeError('path request rejected')
 result=finish(handle.get_result_async(),15);path=[[p.pose.position.x,p.pose.position.y] for p in result.result.path.poses]
 length=sum(math.hypot(q[0]-p[0],q[1]-p[1]) for p,q in zip(path,path[1:]))
 sa=anchor['site_from_odom'];tf=m['fixed_local_map_anchor'];c,s=math.cos(tf[2]),math.sin(tf[2]);cs,ss=math.cos(sa[2]),math.sin(sa[2])
 site=[]
 for x,y in path:
  if m.get('site_from_map'):
   sm=m['site_from_map'];mc,ms=math.cos(sm[2]),math.sin(sm[2]);site.append([sm[0]+mc*x-ms*y,sm[1]+ms*x+mc*y])
  else:
   dx,dy=x-tf[0],y-tf[1];ox,oy=c*dx+s*dy,-s*dx+c*dy;site.append([sa[0]+cs*ox-ss*oy,sa[1]+ss*ox+cs*oy])
 inside=bool(site and all(-.03<=x<=3.03 and -.03<=y<=4.03 for x,y in site))
 out={'point':a.point,'at':time.time(),'map_id':m['map_id'],'action_status':result.status,'path_length_m':length,'path':path,'site_path':site,'inside_user_area':inside,'no_motion':True}
 b.save(r/(a.point+'_latest_path_plan.json'),out);print(json.dumps({k:v for k,v in out.items() if k not in ('path','site_path')}))
 if result.status!=4 or not path or not inside:raise RuntimeError('no qualified Nav2 path')
finally:n.destroy_node();rclpy.try_shutdown()
