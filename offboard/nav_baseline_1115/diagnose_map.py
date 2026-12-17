import json,pathlib,sqlite3,math
import numpy as np
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta.get('reference_manifest',str(r/'map/manifest.json'))).parent;g=json.loads((mp/'raw_grid.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width'])
yy,xx=np.where(ar>=65);res=g['resolution'];ox,oy=g['origin'];tree=cKDTree(np.column_stack((ox+(xx+.5)*res,oy+(yy+.5)*res)))
rows=[]
for d in [r/'trials/20261115_171508',r/'trials/20261115_171713']:
 con=sqlite3.connect('file:'+str(d/'sensors.sqlite3')+'?mode=ro',uri=True)
 scans=list(con.execute("select stamp_ns,cdr from samples where topic='/scan_raw' order by id limit 30"));con.close()
 scores=[]
 for stamp,cdr in scans:
  m=deserialize_message(cdr,LaserScan);rr=np.array(m.ranges);angle=m.angle_min+np.arange(len(rr))*m.angle_increment
  good=np.isfinite(rr)&(rr>.3)&(rr<8.);rr=rr[good];angle=angle[good]
  pts=np.column_stack((.0959394346777203-rr*np.cos(angle),-.0000103974386779226-rr*np.sin(angle)))
  distance=tree.query(pts)[0];inside=(pts[:,0]>=ox)&(pts[:,0]<ox+g['width']*res)&(pts[:,1]>=oy)&(pts[:,1]<oy+g['height']*res)
  scores.append({'stamp':stamp*1e-9,'fraction_10cm':float((distance<=.1).mean()),'p95':float(np.percentile(distance,95)),
   'inside_fraction':float(inside.mean()),'inside_10cm':float((distance[inside]<=.1).mean()),
   'near_2m_fraction_10cm':float((distance[rr<=2]<=.1).mean()),'far_2m_fraction_10cm':float((distance[rr>2]<=.1).mean())})
 rows.append({'source':str(d),'samples':scores})
baseline.save(mp/'alignment_diagnostic.json',rows)
print(json.dumps([{'source':v['source'],'fraction_10cm_mean':float(np.mean([x['fraction_10cm'] for x in v['samples']])), 'p95_mean':float(np.mean([x['p95'] for x in v['samples']]))} for v in rows]))
