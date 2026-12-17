"""Add real static rays to unknown cells, retaining original known geometry."""
import json,pathlib,sqlite3,math,hashlib,uuid,argparse
import numpy as np,cv2,yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
import baseline
parser=argparse.ArgumentParser();parser.add_argument('--trial');parser.add_argument('--pose',nargs=3,type=float);parser.add_argument('--output',default='map_recovery_unknown_extension_v2');args=parser.parse_args()
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());previous=json.loads(pathlib.Path(meta['reference_manifest']).read_text());mp=pathlib.Path(previous['raw_map_yaml']).parent;g=json.loads((mp/'raw_grid.json').read_text());old=np.array(g['data']).reshape(g['height'],g['width']);res=g['resolution'];origin=np.array(g['origin']);pose=np.array(args.pose or previous['final_pose']);trial=pathlib.Path(args.trial) if args.trial else next((r/'trials').glob('*/sensors.sqlite3'));db=sqlite3.connect(str(trial));transforms={}
for row in db.execute("select cdr from samples where topic='/tf_static'"):
 for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
scans=[deserialize_message(row[0],LaserScan) for row in db.execute("select cdr from samples where topic='/scan_raw' order by id")];db.close()
def tf(frame):
 if frame=='base_footprint':return np.eye(4)
 t=transforms[frame];p=t.transform.translation;q=t.transform.rotation;m=np.eye(4);m[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();m[:3,3]=[p.x,p.y,p.z];return tf(t.header.frame_id)@m
c,s=math.cos(pose[2]),math.sin(pose[2]);rot=np.array([[c,-s],[s,c]])
def cloud(m):
 rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;ok=np.isfinite(rr)&(rr>max(.3,m.range_min))&(rr<min(8.,m.range_max));t=tf(m.header.frame_id);p=np.column_stack((rr[ok]*np.cos(a[ok]),rr[ok]*np.sin(a[ok])))@t[:2,:2].T+t[:2,3];return p@rot.T+pose[:2],t[:2,3]@rot.T+pose[:2],rr[ok]
train=scans[:len(scans)//2:8];holdout=scans[len(scans)//2::8];clouds=[cloud(m) for m in train]
lo=origin+np.floor((np.minimum(origin,np.concatenate([p for p,_,_ in clouds]).min(axis=0)-res)-origin)/res)*res;hi=np.maximum(origin+np.array([g['width'],g['height']])*res,np.concatenate([p for p,_,_ in clouds]).max(axis=0)+2*res);shape=np.ceil((hi-lo)/res).astype(int);arr=np.full((shape[1],shape[0]),-1,dtype=np.int16);offset=np.rint((origin-lo)/res).astype(int);view=arr[offset[1]:offset[1]+g['height'],offset[0]:offset[0]+g['width']];view[:]=old;known=arr>=0;free=np.zeros_like(arr,dtype=int);hits=np.zeros_like(arr,dtype=int)
for pts,start,_ in clouds:
 f=np.zeros_like(arr,dtype=np.uint8);h=np.zeros_like(f)
 for endpoint in pts:
  a=np.floor((start-lo)/res).astype(int);b=np.floor((endpoint-lo)/res).astype(int);cv2.line(f,tuple(a),tuple(b),1,1);h[b[1],b[0]]=1
 free+=f;hits+=h
threshold=max(3,math.ceil(.6*len(clouds)));arr[(~known)&(free>=threshold)]=0;arr[(~known)&(hits>=threshold)]=100
yy,xx=np.where(arr>=65);tree=cKDTree(np.column_stack((lo[0]+(xx+.5)*res,lo[1]+(yy+.5)*res)));scores=[]
for m in holdout:
 pts,_,rr=cloud(m);d=tree.query(pts[rr<=3])[0];scores.append(float((d<=.1).mean()))
coverage={}
yy,xx=np.indices(arr.shape);x=lo[0]+(xx+.5)*res;y=lo[1]+(yy+.5)*res
for name,cx,cy in [('A',0,0),('B',1.14,0)]:
 v=arr[(x-cx)**2+(y-cy)**2<=.3**2];coverage[name]={'cells':len(v),'unknown':int((v<0).sum()),'occupied':int((v>=65).sum())}
print('CANDIDATE',scores,'KNOWN_CHANGED',int(np.count_nonzero(view[old>=0]!=old[old>=0])))
if not scores or min(scores)<.9 or not np.array_equal(view[old>=0],old[old>=0]):raise RuntimeError('candidate failed withheld scan or original known geometry preservation')
out=r/args.output;out.mkdir(exist_ok=False);pgm=np.full(arr.shape,205,np.uint8);pgm[arr==0]=254;pgm[arr>=65]=0;cv2.imwrite(str(out/'raw.pgm'),np.flipud(pgm));(out/'raw.yaml').write_text(yaml.safe_dump(dict(image='raw.pgm',resolution=res,origin=[float(lo[0]),float(lo[1]),0.],negate=0,occupied_thresh=.65,free_thresh=.25,mode='trinary')));baseline.save(out/'raw_grid.json',dict(width=int(shape[0]),height=int(shape[1]),resolution=res,origin=lo.tolist(),data=arr.ravel().tolist()))
proof={'source_trial':str(trial),'pose_basis':'static scan registered against old mapped references; preserved map-to-odom','pose':pose.tolist(),'training_scans':len(train),'withheld_scans':len(holdout),'withheld_near_match':scores,'old_known_cells_changed':int(np.count_nonzero(view[old>=0]!=old[old>=0])),'new_free_cells':int(((arr==0)&~known).sum()),'new_occupied_cells':int(((arr>=65)&~known).sum()),'coverage':coverage,'no_hardware_commands':True,'independent_accuracy_acceptance':False}
manifest=dict(previous,map_id=uuid.uuid4().hex,raw_map_yaml=str(out/'raw.yaml'),final_pose=pose.tolist(),previous_map_id=previous['map_id'],mode='assisted_recorded_static_unknown_extension',source_proof=str(out/'proof.json'),hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [out/'raw.pgm',out/'raw.yaml']});baseline.save(out/'proof.json',proof);baseline.save(out/'manifest.json',manifest);print(json.dumps(proof))
