"""Offline evaluate map consistency at independently measured 25 cm, with free yaw."""
import argparse,json,math,pathlib,sqlite3,numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
p=argparse.ArgumentParser();p.add_argument('--trial',default='20261115_184134');a0=p.parse_args()
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());grid=np.array(g['data']).reshape(g['height'],g['width']);yy,xx=np.where(grid>=65);res=g['resolution'];ox,oy=g['origin'];tree=cKDTree(np.column_stack((ox+(xx+.5)*res,oy+(yy+.5)*res)))
con=sqlite3.connect('file:'+str(r/'trials'/a0.trial/'sensors.sqlite3')+'?mode=ro',uri=True)
scans=[deserialize_message(row[0],LaserScan) for row in con.execute("select cdr from samples where topic='/scan_raw' order by id limit 80")];con.close()
out=[]
for index,m in enumerate(scans[::20]):
 rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;v=np.isfinite(rr)&(rr>.3)&(rr<=3.)
 pts=np.column_stack((.0959394347-rr[v]*np.cos(a[v]),-.0000103974-rr[v]*np.sin(a[v])))
 def cloud(p):
  c,s=math.cos(p[2]),math.sin(p[2]);return pts@np.array([[c,-s],[s,c]]).T+p[:2]
 def residual(p):return np.minimum(tree.query(cloud(p))[0],.3)
 fits=[]
 for yaw in np.deg2rad([-6,0,6]):
  fit=least_squares(residual,[.25,0,yaw],bounds=([.15,-.1,-.25],[.35,.1,.25]),loss='soft_l1',f_scale=.03,max_nfev=80)
  fits.append(fit)
 fit=min(fits,key=lambda f:f.cost);poses=[[.25,0,0],[.25,0,-.075],fit.x.tolist()];scores=[]
 for p in poses:
  q=cloud(p);d=tree.query(q)[0];ix=np.floor((q[:,0]-ox)/res).astype(int);iy=np.floor((q[:,1]-oy)/res).astype(int);inside=(ix>=0)&(ix<g['width'])&(iy>=0)&(iy<g['height']);cells=np.full(len(q),-1);cells[inside]=grid[iy[inside],ix[inside]]
  scores.append({'pose':p,'fraction_10cm':float((d<=.1).mean()),'p95':float(np.percentile(d,95)),'unmatched':q[d>.1].tolist(),'unmatched_cell_values':cells[d>.1].tolist()})
 out.append({'sample':index,'rays':len(pts),'scores':scores})
baseline.save(r/'post_motion_map_diagnostic.json',out);print(json.dumps([{'sample':x['sample'],'rays':x['rays'],'scores':[{k:v for k,v in y.items() if k not in ('unmatched','unmatched_cell_values')} for y in x['scores']]} for x in out]),flush=True)
