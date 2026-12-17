"""Offline relocalization against preserved real references. Never publishes ROS."""
import collections,json,math,pathlib,sqlite3,sys,time
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from trace_autonomy.scan_matching import LineReference,compose,relative
import baseline

r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
trial=sorted((r/'trials').glob('*/sensors.sqlite3'))[-1]
db=sqlite3.connect('file:'+str(trial)+'?mode=ro',uri=True)
scans=[deserialize_message(x[0],LaserScan) for x in db.execute("select cdr from samples where topic='/scan_raw' order by id")]
transforms={}
for row in db.execute("select cdr from samples where topic='/tf_static' order by id"):
    for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
db.close()
if len(scans)<50:raise RuntimeError('insufficient current static capture')
def to_base(frame):
    if frame=='base_footprint':return np.eye(4)
    t=transforms[frame];q=t.transform.rotation;p=t.transform.translation
    out=np.eye(4);out[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();out[:3,3]=[p.x,p.y,p.z]
    return to_base(t.header.frame_id)@out
def points(m):
    rr=np.asarray(m.ranges);angle=m.angle_min+np.arange(len(rr))*m.angle_increment
    good=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(3.,m.range_max))
    t=to_base(m.header.frame_id)
    return np.column_stack((rr[good]*np.cos(angle[good]),rr[good]*np.sin(angle[good])))@t[:2,:2].T+t[:2,3]
z=np.load(meta['recovery_checkpoint']);refs=[];cloud=[]
for i in range(int(z['reference_count'][0])):
    ref=LineReference.__new__(LineReference);ref.points=z['points_'+str(i)];ref.normals=z['normals_'+str(i)];ref.tree=cKDTree(ref.points);key=z['key_pose_'+str(i)]
    refs.append((ref,key));c,s=math.cos(key[2]),math.sin(key[2]);cloud.append(ref.points@np.array([[c,-s],[s,c]]).T+key[:2])
tree=cKDTree(np.concatenate(cloud));seed=np.asarray(meta['recovery_seed_pose']);p=points(scans[len(scans)//2])[::2]
candidates=[];started=time.monotonic()
# Search initialization only; accepted fits retain the original solver gates.
for theta in np.linspace(seed[2]-math.pi,seed[2]+math.pi,181):
    c,s=math.cos(theta),math.sin(theta);rotated=p@np.array([[c,-s],[s,c]]).T
    for dx in np.arange(-.6,.601,.08):
        for dy in np.arange(-.6,.601,.08):
            xy=seed[:2]+[dx,dy];d=tree.query(rotated+xy)[0];score=float(np.minimum(d,.15).mean())
            candidates.append((score,float(xy[0]),float(xy[1]),float(theta)))
candidates.sort();unique=[]
for v in candidates:
    pose=np.array(v[1:])
    if all(np.linalg.norm(relative(x,pose)[:2])>.08 or abs(relative(x,pose)[2])>.12 for x in unique):unique.append(pose)
    if len(unique)>=20:break
fits=[];errors=collections.Counter()
for guess in unique:
    for ref,key in refs:
        try:
            local,info=ref.fit(points(scans[len(scans)//2]),relative(key,guess));pose=compose(key,local)
            fits.append((info['rms']/max(.3,info['fraction'])**.5,pose,info))
        except ValueError as e:errors[str(e)]+=1
fits.sort(key=lambda x:x[0]);result={'trial':str(trial),'scans':len(scans),'elapsed':time.monotonic()-started,'coarse_best':candidates[:5],'fit_errors':dict(errors),'fits':[{'score':score,'pose':pose.tolist(),'info':info} for score,pose,info in fits[:10]],'no_control_publishers':True,'independent_pose_truth':False}
if fits:
    guess=fits[0][1];holdout=[]
    for scan in scans[::max(1,len(scans)//15)]:
        options=[]
        for ref,key in refs:
            try:
                local,info=ref.fit(points(scan),relative(key,guess));options.append((info['rms']/max(.3,info['fraction'])**.5,compose(key,local),info))
            except ValueError:pass
        if options:
            _,pose,info=min(options,key=lambda x:x[0]);holdout.append({'pose':pose.tolist(),'info':info})
    result['holdout']=holdout;result['holdout_count']=len(holdout)
    if holdout:
        ar=np.array([x['pose'] for x in holdout]);ar[:,2]=np.unwrap(ar[:,2]);result['pose_pp']=np.ptp(ar,axis=0).tolist();result['recovered_pose']=np.median(ar,axis=0).tolist()
baseline.save(r/'scan_pose_recovery.json',result)
print(json.dumps({k:v for k,v in result.items() if k not in ('holdout','fits')},ensure_ascii=False));print('BEST_FITS',json.dumps(result['fits'][:3]))
