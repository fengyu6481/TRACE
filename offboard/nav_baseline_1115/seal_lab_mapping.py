"""Seal mapping evidence, disarm, and leave sensing available for calibration."""
import base64,hashlib,json,pathlib,subprocess,time
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text())
stop=b.service_stop()
if not stop.get('success'):raise RuntimeError('stop not acknowledged')
b.end_group('recorder')
rr=meta['robot_runtime']
payload=b.remote('tar -czf '+rr+'/mapping_evidence.tgz -C '+rr+' robot_health.json driver_evidence.jsonl robot_bridge_health.json hardware.log robot_monitor.py; base64 -w0 '+rr+'/mapping_evidence.tgz;',timeout=40)
(r/'robot_mapping_evidence.tgz').write_bytes(base64.b64decode(payload))
subprocess.run(['tar','-czf',str(r/'computer_source_final.tgz'),'-C',str(b.ROOT),'trace_autonomy','autonomy_region.json'],check=True)
b.save(r/'tool_source_final.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in b.TOOLS.glob('*.py')})
state=json.loads(b.remote('cat '+rr+'/robot_health.json;'))
last=state['last'];gate=last.get('/trace/gate_state',{});motors=last.get('/ros_robot_controller/set_motor',{})
if gate.get('armed',True) or len(motors.get('motor_rps',[]))!=4 or any(abs(v[1])>1e-8 for v in motors['motor_rps']):raise RuntimeError('final disarm/motors not zero')
b.save(r/'handoff_state.json',dict(checked_at=time.time(),robot_state=state,
    recorder_stopped=True,automatic_motion_pending=False,sensors_and_slam_retained=True,
    saved_map_is_authoritative=True,observation_points_registered=False))
meta=json.loads((r/'manifest.json').read_text());meta.update(evidence_sealed_at=time.time(),
    final_disarmed=True,raw_recording_initial_probe_available=True,automatic_motion_pending=False)
b.save(r/'manifest.json',meta)
report=r/'建图结果.md'
with report.open('a') as f:f.write('\n收尾：原始记录器已结束，车端驱动证据及实际运行源已归档；最后检查门控未使能、四轮指令归零。传感器和SLAM暂留以便观察区域标定，没有待执行运动任务。地图和odom坐标之间的变换随本次地图单独保存；未知栅格保留。\n')
print(json.dumps(dict(disarmed=not gate['armed'],motor_commands_zero=True,robot_evidence_bytes=(r/'robot_mapping_evidence.tgz').stat().st_size,automatic_motion_pending=False)))
