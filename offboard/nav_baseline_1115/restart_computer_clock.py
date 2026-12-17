import baseline,json,time
r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
if meta.get('motion_arm_attempted'):raise RuntimeError('requires a controlled localization recovery after motion')
s=baseline.service_stop()
if not s.get('success'):raise RuntimeError('disarm not acknowledged')
for name in ['navigation','localization','recorder','depth_obstacles','image_processing','scan_sync','odom_guard','line_odometry','computer_bridge']:
 baseline.end_group(name)
baseline.spawn('computer_bridge',['ros2','run','trace_autonomy','offboard_bridge','--role','computer','--port','18765'])
end=time.monotonic()+30
while time.monotonic()<end:
 try:
  x=json.loads((r/'computer_bridge_health.json').read_text())
  if time.time()-x['stamp']<2.5 and x.get('clock_window_samples',0)>=3 and x.get('clock_sync_age',99)<2 and x['connected'] and x['image_connected']:break
 except (FileNotFoundError,json.JSONDecodeError):pass
 time.sleep(.2)
else:raise RuntimeError('new rolling clock not ready')
for name,cmd in [
 ('image_processing',['ros2','run','trace_autonomy','image_processing','--ros-args','-p','use_sim_time:=true']),
 ('line_odometry',['python3','-m','trace_autonomy.line_odometry','--ros-args','-p','use_sim_time:=true','-p','max_range:='+str(baseline.LOCALIZATION_RANGE)]),
 ('odom_guard',['ros2','run','trace_autonomy','laser_odom_guard','--ros-args','-p','use_sim_time:=true','-p','input_topic:=/trace/line/odom']),
 ('scan_sync',['ros2','run','trace_autonomy','scan_sync','--ros-args','-p','use_sim_time:=true']),
 ('depth_obstacles',['ros2','run','trace_autonomy','depth_obstacles','--ros-args','-p','use_sim_time:=true'])]:baseline.spawn(name,cmd)
print('COMPUTER_CLOCK_RESTARTED_DISARMED')
