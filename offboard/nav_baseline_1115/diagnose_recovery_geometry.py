"""Offline map comparison using recorded TF; no ROS publishers."""
import json,sqlite3,math,pathlib
import numpy as np,cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());old=pathlib.Path(meta['recovery_from'])
mp=pathlib.Path(json.loads(pathlib.Path(meta['reference_manifest']).read_text())['raw_map_yaml']).parent
g=json.loads((mp/'raw_grid.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width']);res=g['resolution'];ox,oy=g['origin']
yy,xx=np.where(ar>=65);wall=np.column_stack((ox+(xx+.5)*res,oy+(yy+.5)*res));tree=cKDTree(wall)
transforms={}
def load_trial(path):
 db=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
 scans=[deserialize_message(x[0],LaserScan) for x in db.execute("select cdr from samples where topic='/scan_raw' order by id limit 100")]
 for row in db.execute("select cdr from samples where topic='/tf_static' limit 200"):
  for t in deserialize_message(row[0],TFMessage).transforms:transforms[t.child_frame_id]=t
 db.close();return scans[len(scans)//2]
def mat(frame):
 if frame=='base_footprint':return np.eye(4)
 t=transforms[frame];p=t.transform.translation;q=t.transform.rotation;o=np.eye(4);o[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();o[:3,3]=[p.x,p.y,p.z]
 return mat(t.header.frame_id)@o
im=np.full((1400,1400,3),235,np.uint8)
def pix(p):return tuple(np.rint([(p[0]+3)*140,(6-p[1])*140]).astype(int))
for p in wall:cv2.circle(im,pix(p),2,(50,50,50),-1)
result={}
for name,path,pose,col in [('A',old/'trials/20261115_185303/sensors.sqlite3',[0,0,0],(200,80,20)),('current',next((r/'trials').glob('*/sensors.sqlite3')),json.loads((r/'recovery_map_manifest.json').read_text())['final_pose'],(20,50,220))]:
 m=load_trial(path);rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;valid=np.isfinite(rr)&(rr>.3)&(rr<8);t=mat(m.header.frame_id);base=np.column_stack((rr[valid]*np.cos(a[valid]),rr[valid]*np.sin(a[valid])))@t[:2,:2].T+t[:2,3];c,s=math.cos(pose[2]),math.sin(pose[2]);points=base@np.array([[c,-s],[s,c]]).T+pose[:2];dist=tree.query(points)[0];near=rr[valid]<=3
 ix=np.floor((points[:,0]-ox)/res).astype(int);iy=np.floor((points[:,1]-oy)/res).astype(int);inside=(ix>=0)&(iy>=0)&(ix<g['width'])&(iy<g['height']);vals=np.full(len(ix),-2);vals[inside]=ar[iy[inside],ix[inside]]
 bad=near&(dist>.1);angles=np.degrees(np.arctan2(points[:,1]-pose[1],points[:,0]-pose[0]));sectors=[]
 for lo in range(-180,180,30):
  v=near&(angles>=lo)&(angles<lo+30)
  if v.any():sectors.append({'world_angle':lo,'count':int(v.sum()),'match':float((dist[v]<=.1).mean()),'median_xy':np.median(points[v],axis=0).tolist()})
 result[name]={'near_rays':int(near.sum()),'match':float((dist[near]<=.1).mean()),'bad_unknown':int((bad&(vals<0)).sum()),'bad_free':int((bad&(vals==0)).sum()),'bad_points':points[bad].tolist(),'sectors':sectors}
 for i,p in enumerate(points):cv2.circle(im,pix(p),3 if near[i] else 1,col,-1)
 cv2.putText(im,name,pix(pose[:2]),0,.7,col,2)
for x in np.arange(-2,7,.5):cv2.line(im,pix((x,-3)),pix((x,6)),(210,210,210),1)
cv2.line(im,pix((0,0)),pix((1.14,0)),(0,150,0),3)
cv2.imwrite(str(r/'recovery_geometry.png'),im);baseline.save(r/'recovery_geometry_diagnosis.json',result);print(json.dumps(result))
