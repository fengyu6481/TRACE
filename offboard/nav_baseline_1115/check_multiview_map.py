import argparse,json,math,sqlite3,numpy as np
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
p=argparse.ArgumentParser();p.add_argument('--folder',default='offline_multiview_mapping');p.add_argument('--trial',default='20261115_185838');a0=p.parse_args()
r=baseline.session();mp=r/a0.folder;g=json.loads((mp/'raw_grid.json').read_text());info=json.loads((mp/'result.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width']);res=g['resolution'];ox,oy=g['origin'];yy,xx=np.indices(ar.shape);mx=ox+(xx+.5)*res;my=oy+(yy+.5)*res
coverage={}
for name,x,y in [('A',0.,0.),('B',1.14,0.)]:
 v=ar[(mx-x)**2+(my-y)**2<=.3**2];coverage[name]={'cells':len(v),'unknown':int((v<0).sum()),'occupied':int((v>=65).sum()),'expected_disk_cells_approx':math.pi*.3**2/res**2}
idx=ar>=65;tree=cKDTree(np.column_stack((mx[idx],my[idx])));pose=info['final_pose'];co,si=math.cos(pose[2]),math.sin(pose[2]);rot=np.array([[co,-si],[si,co]])
con=sqlite3.connect('file:'+str(r/'trials'/a0.trial/'sensors.sqlite3')+'?mode=ro',uri=True);rows=con.execute("select cdr from samples where topic='/scan_raw' order by id limit 300").fetchall();con.close();scores=[]
for row in rows[::20]:
 m=deserialize_message(row[0],LaserScan);rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;v=np.isfinite(rr)&(rr>.3)&(rr<=3.)
 pts=np.column_stack((.0959394347-rr[v]*np.cos(a[v]),-.0000103974-rr[v]*np.sin(a[v])))@rot.T+pose[:2];d=tree.query(pts)[0];scores.append(float((d<=.1).mean()))
out={'map_extent':[ox,oy,ox+g['width']*res,oy+g['height']*res],'coverage':coverage,'withheld_post_motion_trial':a0.trial,'match_fraction_10cm':scores,'minimum':min(scores),'reference_final_pose':pose,'not_motion_acceptance':True}
baseline.save(mp/'candidate_check.json',out);print(json.dumps(out))
