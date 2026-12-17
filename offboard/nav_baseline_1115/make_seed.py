"""Isolated diagnostics: median of preserved, explicitly stationary laser acquisitions."""
import pathlib,sqlite3,json,numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
r=baseline.session();trial=sorted((r/'trials').glob('*/sensors.sqlite3'))[-1]
con=sqlite3.connect('file:'+str(trial)+'?mode=ro',uri=True)
scans=[deserialize_message(row[0],LaserScan) for row in con.execute("select cdr from samples where topic='/scan_raw' order by id limit 40")];con.close()
m=scans[0];same=[s for s in scans if len(s.ranges)==len(m.ranges) and abs(s.angle_min-m.angle_min)<1e-6 and abs(s.angle_increment-m.angle_increment)<1e-6]
if len(same)<20:raise RuntimeError('insufficient matching angular grids for a physical stationary median')
ranges=np.array([s.ranges for s in same]);valid=np.isfinite(ranges)&(ranges>=max(.3,m.range_min))&(ranges<=min(8.,m.range_max))
rr=np.nanmedian(np.where(valid,ranges,np.nan),axis=0);good=(valid.sum(axis=0)>=len(same)*.8)&np.isfinite(rr)
angles=m.angle_min+np.arange(len(rr))*m.angle_increment;rr=np.where(good,rr,0.)
pts=np.column_stack((.0959394346777203-rr*np.cos(angles),-.0000103974386779226-rr*np.sin(angles)))
path=r/'stationary_median_reference.npz';np.savez(path,points=pts,valid=good,pose=np.zeros(3))
baseline.save(path.with_suffix('.json'),{'source_trial':str(trial),'source_count':len(same),'valid_rays':int(good.sum()),
    'stationary_confirmation':'user confirms chassis stayed at A; all driver outputs zero','no_fake_motion':True})
print(path)
