import baseline,json,time,shutil
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());proof=json.loads((r/'replay_20261115_193152_range_3.0_candidate/result.json').read_text())
if proof['faults'] or proof['rejected'] or proof['published']<800:raise RuntimeError('restore regression failed')
health=json.loads(baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if health['last']['/trace/gate_state']['armed']:raise RuntimeError('must be disarmed')
if (baseline.ROOT/'data/localization_fault.json').exists():raise RuntimeError('fault remains')
p=baseline.ROOT/'trace_autonomy/trace_autonomy/scan_matching.py';old=p.read_text();shutil.copyfile(p,r/'scan_matching_before_normal_span.py')
candidate=(r/'line_odometry_normal_span_candidate.py').read_text();start=candidate.index(' def __init__(self,points,valid):');end=candidate.index('LineReference=AdaptiveLineReference')
ctor=candidate[start:end].replace('  from scipy.spatial import cKDTree\n','')
a=old.index(' def __init__(self,points,valid):');b=old.index(' def fit(',a);fixed=old[:a]+ctor+old[b:];compile(fixed,str(p),'exec')
line=baseline.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py';s=line.read_text();shutil.copyfile(line,r/'line_odometry_before_normal_deploy.py')
needle='     self.references.append((LineReference(pts,valid),pose.copy()))'
if needle not in s:raise RuntimeError('keyframe code mismatch')
s=s.replace(needle,"     try:new_reference=LineReference(pts,valid)\n     except ValueError:return  # Published pose remains valid; skip an unusable keyframe.\n     self.references.append((new_reference,pose.copy()))")
compile(s,str(line),'exec');baseline.end_group('line_odometry');p.write_text(fixed);line.write_text(s)
checkpoint=r/'replay_20261115_193152_range_3.0_candidate/reference_checkpoint.npz'
baseline.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:=3.0','-p','reference_checkpoint:='+str(checkpoint)])
meta['normal_span_repair']={'at':time.time(),'spans':[2,3,4],'minimum_baseline_m':.03,'maximum_baseline_m':.30,'all_intermediate_rays_valid':True,'quality_gates_unchanged':True,'checkpoint':str(checkpoint)}
baseline.save(r/'manifest.json',meta);print('NEAR_REFERENCE_NORMAL_SPAN_REPAIR_DEPLOYED_DISARMED')
