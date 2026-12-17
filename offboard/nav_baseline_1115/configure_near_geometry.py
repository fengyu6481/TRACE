"""Deploy a configurable registration range; all protection/solver thresholds unchanged."""
import pathlib,hashlib,time,json,subprocess,yaml
import baseline
r=baseline.session();root=baseline.ROOT;p=root/'trace_autonomy/trace_autonomy/line_odometry.py'
subprocess.run(['tar','-czf',str(r/'computer_source_before_near_geometry.tgz'),'-C',str(root),'trace_autonomy'],check=True)
s=p.read_text()
needle="self.declare_parameter('initial_pose_file','');self.tf=Buffer()"
if "self.declare_parameter('max_range'" not in s:
 if needle not in s:raise RuntimeError('unexpected LineOdometry owning source')
 s=s.replace(needle,"self.declare_parameter('max_range',8.);self.max_range=float(self.get_parameter('max_range').value)\n  if not .5<=self.max_range<=8.:raise ValueError('invalid registration range')\n  "+needle)
 s=s.replace('(rr<=min(8.,m.range_max))','(rr<=min(self.max_range,m.range_max))')
 s=s.replace('keyframes=self.reference_changed,seed=self.seed)','keyframes=self.reference_changed,seed=self.seed,max_range=self.max_range)')
 p.write_text(s)
nav=root/'trace_autonomy/config/nav2.yaml';cfg=yaml.safe_load(nav.read_text());previous=cfg['amcl']['ros__parameters']['laser_max_range'];cfg['amcl']['ros__parameters']['laser_max_range']=3.
nav.write_text(yaml.safe_dump(cfg,sort_keys=False))
baseline.save(r/'near_geometry_change.json',{'at':time.time(),'previous_amcl_range':previous,'registration_range_m':3.,'scope':'registration, AMCL and reference mapping; raw full scan retained for collision monitoring and records',
 'reason':'preserved static input drift 4.26cm ->0.93cm; independent 25cm real motion replay estimates25.42cm; map mismatch after small motion in far returns',
 'unproven_cause':'floor/attitude-related return changes not conclusively established','solver_quality_gates_unchanged':True,'freshness_limits_unchanged':True})
print('NEAR_GEOMETRY_CONFIGURATION_WRITTEN')
