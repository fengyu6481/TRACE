"""Read-only floor-plane analysis using preserved registered depth and calibration."""
import json,pathlib,sqlite3,sys,cv2,numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image,CameraInfo,LaserScan
from tf2_msgs.msg import TFMessage
from scipy.spatial import cKDTree
import baseline
def matrix(t):
 q=t.rotation;x,y,z,w=q.x,q.y,q.z,q.w
 return np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
def transform_table(con):
 ts={}
 for row in con.execute("select cdr from samples where topic='/tf_static' order by id"):
  for t in deserialize_message(row[0],TFMessage).transforms:ts[t.child_frame_id]=t
 def get(frame):
  if frame=='base_footprint':return np.eye(3),np.zeros(3)
  t=ts[frame];rp,tp=get(t.header.frame_id);return rp@matrix(t.transform),rp@np.array([t.transform.translation.x,t.transform.translation.y,t.transform.translation.z])+tp
 return get
out=[];rng=np.random.default_rng(42)
for name in ['20261115_174455','20261115_174718']:
 p=baseline.session()/'trials'/name/'sensors.sqlite3';con=sqlite3.connect('file:'+str(p)+'?mode=ro',uri=True);get=transform_table(con)
 ci=deserialize_message(con.execute("select cdr from samples where topic='/trace/rgb/camera_info' limit 1").fetchone()[0],CameraInfo)
 rows=con.execute("select cdr from samples where topic='/trace/depth/image_raw' order by id limit 1").fetchall();m=deserialize_message(rows[0][0],Image)
 raw=np.frombuffer(m.data,dtype='<u2').reshape(m.height,m.step//2)[:,:m.width].astype(float)*.001
 vv,uu=np.mgrid[0:m.height:4,0:m.width:4];zz=raw[::4,::4];v=np.isfinite(zz)&(zz>.25)&(zz<6.)&(vv>m.height*.55)
 print('DEPTH_GEOMETRY',name,m.encoding,[m.width,m.height],ci.width,ci.height,'range_nonzero',np.percentile(zz[zz>0],[10,50,90]).tolist() if (zz>0).any() else None,'floor_roi_valid',int(v.sum()),flush=True)
 if v.sum()<20:out.append({'trial':name,'floor_plane_available':False,'reason':'insufficient lower-image valid depth'});con.close();continue
 uv=np.column_stack((uu[v],vv[v])).astype(float).reshape(-1,1,2);xy=cv2.undistortPoints(uv,np.array(ci.k).reshape(3,3),np.array(ci.d)).reshape(-1,2)
 pc=np.column_stack((xy[:,0]*zz[v],xy[:,1]*zz[v],zz[v]));rot,tr=get(m.header.frame_id);pts=pc@rot.T+tr
 best=None
 for _ in range(400):
  sample=pts[rng.choice(len(pts),3,replace=False)];n=np.cross(sample[1]-sample[0],sample[2]-sample[0]);norm=np.linalg.norm(n)
  if norm<1e-6:continue
  n/=norm
  if n[2]<0:n=-n
  d=-n@sample[0]
  if n[2]<.9 or abs(d)>.25:continue
  g=np.abs(pts@n+d)<.01
  if best is None or g.sum()>best[0]:best=(g.sum(),n,d,g)
 if best is None:raise RuntimeError('floor plane not found')
 _,n,d,g=best;pp=pts[g];center=pp.mean(axis=0);_,_,vvv=np.linalg.svd(pp-center,full_matrices=False);n=vvv[-1]
 if n[2]<0:n=-n
 d=-n@center
 lm=deserialize_message(con.execute("select cdr from samples where topic='/scan_raw' order by id limit 1").fetchone()[0],LaserScan)
 rr=np.array(lm.ranges);a=lm.angle_min+np.arange(len(rr))*lm.angle_increment;valid=np.isfinite(rr)&(rr>.3)&(rr<8.)
 scan=np.column_stack((rr[valid]*np.cos(a[valid]),rr[valid]*np.sin(a[valid]),np.zeros(valid.sum())));sr,st=get(lm.header.frame_id);sp=scan@sr.T+st;heights=sp@n+d
 item={'trial':name,'depth_points':len(pts),'floor_inliers':len(pp),'floor_rms_m':float(np.sqrt(np.mean((pp@n+d)**2))),
  'floor_normal_base':n.tolist(),'plane_offset_m':float(d),'floor_plane_roll_pitch_deg':[float(np.rad2deg(np.arctan2(n[1],n[2]))),float(np.rad2deg(np.arctan2(-n[0],np.hypot(n[1],n[2]))))],
  'laser_points':len(sp),'near_ground_3cm':int((abs(heights)<.03).sum()),'height_p10_p50_p90':np.percentile(heights,[10,50,90]).tolist(),'laser_above_ground_5cm':int((heights>.05).sum())}
 out.append(item);con.close()
baseline.save(baseline.session()/'floor_plane_diagnostic.json',out);print(json.dumps(out),flush=True)
mode=json.loads((baseline.session()/'lidar_mode_comparison.json').read_text())['modes']
clouds={}
for name,x in mode.items():
 rr=np.array([np.nan if v is None else v for v in x['median_ranges']]);a=x['angle_min']+np.arange(len(rr))*x['angle_increment'];good=np.isfinite(rr)
 clouds[name]=np.column_stack((rr[good]*np.cos(a[good]),rr[good]*np.sin(a[good])))
tree=cKDTree(clouds['Sensitivity_current']);result={k:np.percentile(tree.query(v)[0],[50,95]).tolist() for k,v in clouds.items()}
baseline.save(baseline.session()/'lidar_mode_distance_comparison.json',result);print('MODES_POINT_DISTANCE_P50_P95',json.dumps(result),flush=True)
