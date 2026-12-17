import baseline,json,time,shutil
r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
result=json.loads((r/'replay_20261115_192501_range_3.0_candidate/result.json').read_text())
if result['faults'] or result['rejected'] or result['published']<800:raise RuntimeError('offline restore not verified')
health=json.loads(baseline.remote('cat '+meta['robot_runtime']+'/robot_health.json;'))
if health['last']['/trace/gate_state']['armed']:raise RuntimeError('not disarmed')
if (baseline.ROOT/'data/localization_fault.json').exists():raise RuntimeError('guard fault requires diagnosis')
checkpoint=r/'replay_20261115_192501_range_3.0_candidate/reference_checkpoint.npz'
p=baseline.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py';shutil.copyfile(p,r/'line_odometry_before_restore.py')
baseline.end_group('line_odometry');shutil.copyfile(r/'line_odometry_keyframe_candidate.py',p)
baseline.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:=3.0','-p','reference_checkpoint:='+str(checkpoint)])
meta.update(odometry_repair={'changed_at':time.time(),'reason':'reference overlap lost before old .5rad update threshold','translation_keyframe_m':.15,'angle_keyframe_rad':.12,'quality_gates_unchanged':True,'restored_checkpoint':str(checkpoint),'coordinate_origin_retained':True},baseline_acceptance_complete=False)
baseline.save(r/'manifest.json',meta);print('REPAIRED_ODOMETRY_RESTORED_DISARMED')
