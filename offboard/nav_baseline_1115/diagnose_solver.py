"""Offline correspondence diagnosis; never connects to robot or publishes ROS."""
import os,sys,json,pathlib,sqlite3,math,time
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from trace_autonomy.scan_matching import LineReference
import baseline

trial=pathlib.Path(sys.argv[1]);con=sqlite3.connect('file:'+str(trial/'sensors.sqlite3')+'?mode=ro',uri=True)
scans=[deserialize_message(r[0],LaserScan) for r in con.execute("select cdr from samples where topic='/scan_raw' order by id")];con.close()
def points(m):
 rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment
 valid=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(8.,m.range_max))
 rr=np.where(valid,rr,0.)
 # Verified official fixed rear-facing lidar mount.
 return np.column_stack((-rr*np.cos(a)+.0959394347,-rr*np.sin(a)-.0000103974)),valid
def chord_good(p,v):
 d=np.roll(p,-2,axis=0)-np.roll(p,2,axis=0);n=np.linalg.norm(d,axis=1)
 return v&np.roll(v,2)&np.roll(v,-2)&(n>.03)&(n<.30)
frames=[points(m) for m in scans]
out={'trial':str(trial),'input':len(frames),'modes':{}}
print('scan_metadata',json.dumps([[m.angle_min,m.angle_max,m.angle_increment,m.scan_time,m.time_increment] for m in [scans[0],scans[len(scans)//2],scans[-1]]]),flush=True)
p0,v0=frames[0];pl,vl=frames[-1];d=pl-p0;gv=v0&vl
print('range_sectors',json.dumps([{'rays':[i,i+90],'valid':int(gv[i:i+90].sum()),'median_delta':np.median(d[i:i+90][gv[i:i+90]],axis=0).tolist()} for i in range(0,len(gv),90)]),flush=True)
for mode in ['original','source_geometry','fixed_guess','source_geometry_fixed_guess']:
 ref=LineReference(*frames[0]);pose=np.zeros(3);rows=[];bad=0;start=time.monotonic()
 for i,(p,v) in enumerate(frames):
  if 'source_geometry' in mode:v=chord_good(p,v)
  try:pose,info=ref.fit(p[v],np.zeros(3) if 'fixed_guess' in mode else pose);rows.append([i,*pose,info['rms'],info['iterations']])
  except ValueError:bad+=1
 a=np.array(rows)
 result={'pp':np.ptp(a[:,1:4],axis=0).tolist(),'first':a[0].tolist(),'last':a[-1].tolist(),'rejected':bad,'iteration_cap_count':int((a[:,-1]==20).sum()),'elapsed':time.monotonic()-start}
 out['modes'][mode]=result
 print(mode,json.dumps(result),flush=True)
 baseline.save(baseline.session()/('solver_'+mode+'_poses.json'),rows)
baseline.save(baseline.session()/'solver_diagnostic.json',out)
