"""Reset candidate odom at physically unchanged A, without restarting sensors."""
import json,time
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
if meta.get('physical_A_binding_valid') is not True or meta.get('motion_arm_attempted'):
 raise RuntimeError('static reanchor requires the user-confirmed unchanged A, with no arm attempts')
old=json.loads((r/'line_odometry_health.json').read_text())
if time.time()-old['stamp']>3:raise RuntimeError('candidate not live')
s=baseline.service_stop()
if not s.get('success'):raise RuntimeError('disarm not acknowledged')
for name in ['navigation','localization','mapping','scan_sync','odom_guard','line_odometry']:
 baseline.end_group(name)
baseline.save(r/('reanchor_'+str(time.time_ns())+'.json'),{
 'before':old,'origin':[0.,0.,0.],'at':time.time(),
 'basis':'user confirms chassis continuously motionless at physical A; no arm transaction in this session',
 'sensor_drivers_restarted':False,'acceptance_required_after_reset':True})
baseline.spawn('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:='+str(baseline.LOCALIZATION_RANGE)])
baseline.spawn('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom'])
baseline.spawn('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true'])
print('STATIC_A_REANCHORED_WITH_SENSORS_CONTINUOUS',flush=True)
