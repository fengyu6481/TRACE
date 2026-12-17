"""Load the exported map with the actual Nav2 map server in isolated domain 45."""
import json,os,pathlib,signal,subprocess,time
import cv2,numpy as np,yaml
import baseline as b
os.environ['ROS_DOMAIN_ID']='45'
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
proc=subprocess.Popen(['ros2','run','nav2_map_server','map_server','--ros-args','-r','__node:=export_reload_server',
    '-p','yaml_filename:='+str(mp/'map.yaml')],stdout=open(mp/'reload.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();n=rclpy.create_node('mapping_export_verification');grids=[]
sub=n.create_subscription(OccupancyGrid,'/map',lambda m:grids.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
client=n.create_client(ChangeState,'/export_reload_server/change_state')
proof=dict(isolated_domain=45,hardware_control=False,loaded=False)
try:
    if not client.wait_for_service(timeout_sec=12):raise RuntimeError('map server lifecycle unavailable')
    for transition in (1,3):
        request=ChangeState.Request();request.transition.id=transition;f=client.call_async(request)
        rclpy.spin_until_future_complete(n,f,timeout_sec=10)
        if not f.done() or not f.result().success:raise RuntimeError('map server transition failed')
    end=time.monotonic()+5
    while not grids and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
    if not grids:raise RuntimeError('no map published after reload')
    m=grids[-1];g=json.loads((mp/'raw_grid.json').read_text());raw=np.asarray(g['data']);expected=np.full(raw.shape,-1)
    expected[(raw>=0)&(raw<=25)]=0;expected[raw>=65]=100
    actual=np.asarray(m.data)
    proof.update(expected_values=np.unique(expected,return_counts=True)[1].tolist(),loaded_values=np.unique(actual,return_counts=True)[1].tolist(),
        loaded_origin=[m.info.origin.position.x,m.info.origin.position.y],source_origin=g['origin'],
        mismatched_cells=int(np.sum(actual!=expected)),mismatch_pairs=np.unique(np.c_[expected[actual!=expected],actual[actual!=expected]],axis=0).tolist())
    proof.update(loaded=True,width=m.info.width,height=m.info.height,resolution=m.info.resolution,
        dimensions_match=m.info.width==g['width'] and m.info.height==g['height'],
        classified_occupancy_matches=bool(np.array_equal(expected,np.asarray(m.data))),
        origin_matches=abs(m.info.origin.position.x-g['origin'][0])<1e-6 and abs(m.info.origin.position.y-g['origin'][1])<1e-6)
    proof['passed']=all(proof[k] for k in ('loaded','dimensions_match','classified_occupancy_matches','origin_matches'))
except Exception as e:proof.update(passed=False,error=str(e))
finally:
    b.save(mp/'reload_verification.json',proof);print(json.dumps(proof),flush=True)
    n.destroy_node();rclpy.try_shutdown();os.killpg(proc.pid,signal.SIGINT)
    try:proc.wait(timeout=5)
    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
if not proof.get('passed'):raise RuntimeError('map reload verification failed')
