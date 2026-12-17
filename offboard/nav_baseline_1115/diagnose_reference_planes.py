"""Compare each user-placed plane independently; no navigation/control."""
import json,sqlite3,math,numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
r=baseline.session();out={}
for trial,dx in [('20261115_185303',0.),('20261115_185838',.25)]:
 con=sqlite3.connect('file:'+str(r/'trials'/trial/'sensors.sqlite3')+'?mode=ro',uri=True);rows=con.execute("select cdr from samples where topic='/scan_raw' order by id limit 100 offset 30").fetchall();con.close();planes={'front':[],'left':[]}
 for row in rows[::3]:
  m=deserialize_message(row[0],LaserScan);rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;v=np.isfinite(rr)&(rr>.3)&(rr<3)
  pts=np.column_stack((.0959394347-rr[v]*np.cos(a[v]),-.0000103974-rr[v]*np.sin(a[v])))
  for name,mask in [('front',(pts[:,0]>1.98-dx)&(pts[:,0]<2.3-dx)&(pts[:,1]>-.22)&(pts[:,1]<.35)),('left',(pts[:,1]>.85)&(pts[:,1]<1.15)&(pts[:,0]>-.25-dx)&(pts[:,0]<.25-dx))]:
   q=pts[mask]
   if len(q)<10:continue
   mu=q.mean(axis=0);u,s,vh=np.linalg.svd(q-mu,full_matrices=False);direction=vh[0];angle=math.atan2(direction[1],direction[0])
   if name=='front':angle=(angle-math.pi/2+math.pi/2)%math.pi-math.pi/2
   else:angle=(angle+math.pi/2)%math.pi-math.pi/2
   normal=np.array([-direction[1],direction[0]]);residual=(q-mu)@normal
   planes[name].append({'center':mu.tolist(),'angle_offset_deg':math.degrees(angle),'rms_m':float(np.std(residual)),'points':len(q)})
 out[trial]={k:{'scans':len(v),'median_center':np.median([x['center'] for x in v],axis=0).tolist(),'median_angle_offset_deg':float(np.median([x['angle_offset_deg'] for x in v])),'median_rms_m':float(np.median([x['rms_m'] for x in v])),'median_points':float(np.median([x['points'] for x in v]))} for k,v in planes.items() if v}
baseline.save(r/'reference_planes_diagnostic.json',out);print(json.dumps(out))
