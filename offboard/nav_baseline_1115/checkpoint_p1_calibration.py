"""Save current parked state and calibration progress without motion."""
import argparse,json,pathlib,time,hashlib
import baseline as b
p=argparse.ArgumentParser();p.add_argument('--next-stage',default='P1 clear-region calibration after user removes only red target');args=p.parse_args()
r=b.session();meta=json.loads((r/'manifest.json').read_text())
health=json.loads(b.remote('cat '+meta['robot_runtime']+'/robot_health.json'))
last=health.get('last',{});gate=last.get('/trace/gate_state',{});motor=last.get('/ros_robot_controller/set_motor',{});cmd=last.get('/trace/driver_cmd',{})
fresh=time.time()-health['stamp']<4 and all(0<=health['stamp']-v.get('time',0)<2 for v in (gate,motor,cmd))
parked=fresh and gate.get('armed') is False and len(motor.get('motor_rps',[]))==4 and all(abs(x[1])<1e-9 for x in motor['motor_rps']) and all(abs(cmd.get(k,1))<1e-9 for k in ('linear_x','linear_y','angular_z'))
report=dict(at=time.time(),current_disarmed_zero_commands_verified=parked,hardware_health=health,
 next_stage=args.next_stage,
 motion_permitted=False,navigation_verified=False,visibility_calibrated=False,
 detector_source_sha256=hashlib.sha256((b.ROOT/'trace_autonomy/trace_autonomy/perception.py').read_bytes()).hexdigest())
b.save(r/'P1_calibration_checkpoint.json',report)
checks=sorted([(f,json.loads(f.read_text())) for f in r.glob('static_check_*.json')],key=lambda x:x[1]['finished_at'])
if checks:
 f,d=checks[-1];meta.update(static_check_passed=d['passed'],static_check_file=str(f),static_check_history=[dict(file=str(cf),passed=cd['passed'],pose_pp=cd.get('pose_pp')) for cf,cd in checks])
meta.update(calibration_next_stage=report['next_stage'],latest_parked_checkpoint=str(r/'P1_calibration_checkpoint.json'),motion_permitted=False)
b.save(r/'manifest.json',meta)
if not parked:raise RuntimeError('current parked evidence failed; inspect checkpoint')
print(json.dumps(dict(current_disarmed_zero_commands_verified=parked,battery_mv=last.get('/ros_robot_controller/battery',{}).get('millivolts'),static_checks=[x[1]['passed'] for x in checks],next_stage=report['next_stage'])))
