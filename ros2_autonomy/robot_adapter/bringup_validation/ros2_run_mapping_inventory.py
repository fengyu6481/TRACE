import rclpy,time,json,pathlib,signal
from rclpy.action import ActionClient
from trace_interfaces.action import RunMission
rclpy.init();n=rclpy.create_node('trace_mission_client')
client=ActionClient(n,RunMission,'/trace/run_mission')
if not client.wait_for_server(timeout_sec=20):raise RuntimeError('mission server unavailable')
def feedback(m):
 f=m.feedback
 print(json.dumps(dict(stage=f.stage,views=f.completed_views,objects=f.confirmed_objects,detail=f.detail)),flush=True)
req=RunMission.Goal(mode='map_and_inventory',target_color='',timeout_sec=900.)
f=client.send_goal_async(req,feedback_callback=feedback)
rclpy.spin_until_future_complete(n,f,timeout_sec=10)
h=f.result()
if not h or not h.accepted:raise RuntimeError('mission rejected')
pathlib.Path('src/trace/data/autonomy_20261113/active_goal.txt').write_text(bytes(h.goal_id.uuid).hex())
def stop(sig,frame):h.cancel_goal_async()
signal.signal(signal.SIGINT,stop)
f=h.get_result_async();start=time.monotonic()
while not f.done() and time.monotonic()-start<950:rclpy.spin_once(n,timeout_sec=.1)
if not f.done():
 h.cancel_goal_async()
 raise RuntimeError('mission result timeout; cancellation requested')
res=f.result()
out=dict(action_status=res.status,status=res.result.status,map_id=res.result.map_id,evidence_path=res.result.evidence_path,detail=res.result.detail)
pathlib.Path('src/trace/data/autonomy_20261113/mission_client_result.json').write_text(json.dumps(out,indent=2))
print('RESULT '+json.dumps(out),flush=True)
n.destroy_node();rclpy.shutdown()
