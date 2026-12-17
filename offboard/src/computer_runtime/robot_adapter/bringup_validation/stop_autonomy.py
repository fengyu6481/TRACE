#!/usr/bin/env python3
"""Stop only this experiment's saved process groups, after requesting zero output."""
import os,signal,pathlib,time,subprocess,json
ROOT=pathlib.Path('/home/ubuntu/ros2_ws/src/trace')
R=ROOT/'data/autonomy_20261113'
def members(pgid):
 out=[]
 for item in pathlib.Path('/proc').iterdir():
  if not item.name.isdigit():continue
  try:
   if os.getpgid(int(item.name))==pgid:
    out.append((int(item.name),(item/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')))
  except (ProcessLookupError,FileNotFoundError,PermissionError):pass
 return out
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
rclpy.init();node=Node('trace_final_stop')
client=node.create_client(Trigger,'/trace/stop')
stop_result={'available':client.wait_for_service(timeout_sec=5)}
if stop_result['available']:
 future=client.call_async(Trigger.Request())
 rclpy.spin_until_future_complete(node,future,timeout_sec=5)
 response=future.result()
 stop_result.update(success=bool(response and response.success),message=response.message if response else 'timeout')
node.destroy_node();rclpy.shutdown()
(R/'final_stop_service.json').write_text(json.dumps(stop_result,indent=2))
report=[]
for name in ('mission','navigation','localization','mapping','sensor_rate','depth_obstacles','laser_odom_guard','gate_override','hardware'):
 path=R/(name+'.pid')
 if not path.exists():continue
 pgid=int(path.read_text());group=members(pgid)
 if not group:continue
 if not any('trace_autonomy' in cmd for _,cmd in group):
  report.append(dict(name=name,pgid=pgid,status='skipped_unverified_group',members=group));continue
 try:os.killpg(pgid,signal.SIGINT)
 except ProcessLookupError:continue
 for _ in range(50):
  running=[]
  for pid,cmd in members(pgid):
   try:
    if pathlib.Path('/proc/'+str(pid)+'/stat').read_text().split()[2]!='Z':running.append(pid)
   except FileNotFoundError:pass
  if not running:break
  time.sleep(.1)
 else:
  # Launch groups belong to this experiment; SIGTERM only after the graceful stop.
  os.killpg(pgid,signal.SIGTERM);time.sleep(.3)
 report.append(dict(name=name,pgid=pgid,status='stop_signals_sent',remaining=members(pgid)))
(R/'shutdown_processes.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
