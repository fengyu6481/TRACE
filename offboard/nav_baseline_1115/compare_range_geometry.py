"""Offline only: compare near geometry on stationary and independently measured motion."""
import pathlib,sqlite3,json,time,numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from trace_autonomy.scan_matching import LineReference,relative
import baseline
out=[]
for name in ['20261115_173005','20261115_174639']:
 con=sqlite3.connect('file:'+str(baseline.session()/'trials'/name/'sensors.sqlite3')+'?mode=ro',uri=True)
 scans=[deserialize_message(row[0],LaserScan) for row in con.execute("select cdr from samples where topic='/scan_raw' order by id")];con.close()
 for max_range in [8.,3.,2.5]:
  reference=None;pose=np.zeros(3);rows=[];errors={};counts=[];conditions=[];rms=[]
  for m in scans:
   rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;valid=np.isfinite(rr)&(rr>=.3)&(rr<=max_range);rr=np.where(valid,rr,0.)
   pts=np.column_stack((.0959394347-rr*np.cos(a),-.0000103974-rr*np.sin(a)))
   try:
    if reference is None:reference=LineReference(pts,valid)
    pose,info=reference.fit(pts[valid],pose);rows.append(pose.copy());counts.append(info['count']);conditions.append(info['condition']);rms.append(info['rms'])
   except ValueError as e:errors[str(e)]=errors.get(str(e),0)+1
  result={'trial':name,'max_range':max_range,'input':len(scans),'accepted':len(rows),'errors':errors,'pose_pp':np.ptp(rows,axis=0).tolist() if rows else None,'final_pose':pose.tolist(),'minimum_match_count':min(counts) if counts else None,'condition_max':max(conditions) if conditions else None,'rms_p95':float(np.percentile(rms,95)) if rms else None,
          'independent_forward_truth_m':.25 if name=='20261115_174639' else 0.,'not_deployed':True}
  out.append(result);print(json.dumps(result),flush=True)
baseline.save(baseline.session()/'range_geometry_comparison.json',out)
