import tempfile,pathlib,types,math,json,sqlite3
import numpy as np,cv2
from trace_autonomy.object_memory import ObjectMemory
from trace_autonomy.perception import detect_blocks
from trace_autonomy.planning import reachable,frontier_candidates,grid_to_world,world_to_grid
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo
from nav_msgs.msg import OccupancyGrid

with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/'events.sqlite3'
 db=sqlite3.connect(p);db.execute('CREATE TABLE legacy_test(value TEXT)');db.execute("INSERT INTO legacy_test VALUES('preserved')");db.commit();db.close()
 mem=ObjectMemory(p)
 def sample(x):return dict(position=[x,0.,.03],sigma=.06)
 a=mem.confirm('map_a','red',[sample(0),sample(.01)],'estimated')
 assert a and a['change']=='first_seen'
 b=mem.confirm('map_a','red',[sample(.6),sample(.61)],'estimated')
 assert b and b['change']=='moved'
 assert mem.latest('map_b','red') is None
 assert mem.confirm('map_a','blue',[sample(0),sample(1)],'estimated') is None
 assert mem.db.execute('SELECT value FROM legacy_test').fetchone()[0]=='preserved'
 assert mem.db.execute('SELECT count(*) FROM autonomy_events').fetchone()[0]==2
 print('PASS append-only memory, map isolation, statistical movement, ambiguity, legacy preservation')

m=OccupancyGrid();m.info.width=60;m.info.height=60;m.info.resolution=.05;m.info.origin.orientation.w=1.
g=np.zeros((60,60),np.int8);g[:2,:]=100;g[-2:,:]=100;g[:,:2]=100;g[:,-2:]=100
g[:,30]=100;g[:,40:]=-1
m.data=g.ravel().tolist()
arr,free,dist=reachable(m,(.75,1.5,0))
assert not np.isfinite(dist[:,31:]).any()
for xy in [(15,15),(25,35)]:
 assert world_to_grid(m,*grid_to_world(m,*xy))==xy
assert not frontier_candidates(m,(.75,1.5,0),[])
print('PASS reachability cannot cross obstacle or unknown and grid transforms roundtrip')

info=CameraInfo();info.width=640;info.height=480;info.k=[500.,0.,320.,0.,500.,240.,0.,0.,1.];info.d=[0.]*5
t=TransformStamped();t.transform.translation.z=.2
q=t.transform.rotation;q.x=-.5;q.y=.5;q.z=-.5;q.w=.5
im=np.zeros((480,640,3),np.uint8);im[330:350,310:330]=(0,0,255)
depth=np.full((480,640),.8,np.float32)
det=detect_blocks(im,depth,info,t)
assert len(det)==1 and det[0]['color']=='red' and .02<det[0]['position'][2]<.07,det
im[330:350,410:430]=(0,0,255)
assert not detect_blocks(im,depth,info,t)
depth[:]=0.
assert not detect_blocks(im,depth,info,t)
print('PASS RGBD metric projection, competing same-color rejection, invalid depth rejection')
print('ALL_CORE_CHECKS_PASSED')
